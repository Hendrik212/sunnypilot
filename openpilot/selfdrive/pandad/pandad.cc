#include "selfdrive/pandad/pandad.h"
#include "selfdrive/pandad/adas_standby.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bitset>
#include <cassert>
#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <memory>
#include <thread>
#include <utility>

#include <sys/stat.h>
#include <unistd.h>

#include "openpilot/cereal/gen/cpp/car.capnp.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "openpilot/cereal/services.h"
#include "common/ratekeeper.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "common/hardware/hw.h"

#define MAX_IR_PANDA_VAL 50
#define CUTOFF_IL 400
#define SATURATE_IL 1000

ExitHandler do_exit;
// last sendcan from card (its only publisher); AdasEarlyOff hands its standby frames over to card on the first one
static std::atomic<uint64_t> g_last_sendcan_ns{0};

bool process_mads_heartbeat(SubMaster *sm) {
  const auto &mads = (*sm)["selfdriveStateSP"].getSelfdriveStateSP().getMads();
  return sm->allAliveAndValid({"selfdriveStateSP"}) && mads.getEnabled();
}

Panda *connect(std::string serial) {
  std::unique_ptr<Panda> panda;
  try {
    panda = std::make_unique<Panda>(serial);
  } catch (std::exception &e) {
    return nullptr;
  }

  // common panda config
  if (getenv("BOARDD_LOOPBACK")) {
    panda->set_loopback(true);
  }

  for (int i = 0; i < PANDA_CAN_CNT; i++) {
    panda->set_can_fd_auto(i, true);
  }

  bool is_supported_panda = std::find(SUPPORTED_PANDA_TYPES.begin(), SUPPORTED_PANDA_TYPES.end(), panda->hw_type) != SUPPORTED_PANDA_TYPES.end();

  if (!is_supported_panda) {
    LOGW("panda %s is not supported (hw_type: %i), skipping firmware check...", panda->hw_serial().c_str(), static_cast<uint16_t>(panda->hw_type));
    return panda.release();
  }

  if (!panda->up_to_date() && !getenv("BOARDD_SKIP_FW_CHECK")) {
    throw std::runtime_error("Panda firmware out of date. Run pandad.py to update.");
  }

  return panda.release();
}

void can_send_thread(Panda *panda, bool fake_send) {
  util::set_thread_name("pandad_can_send");

  AlignedBuffer aligned_buf;
  std::unique_ptr<SubSocket> subscriber(SubSocket::create("sendcan", false, services.at("sendcan").queue_size));
  assert(subscriber != NULL);
  subscriber->setTimeout(100);

  // run as fast as messages come in
  while (!do_exit) {
    std::unique_ptr<Message> msg(subscriber->receive());
    if (!msg) {
      continue;
    }

    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(msg.get()));
    cereal::Event::Reader event = cmsg.getRoot<cereal::Event>();
    g_last_sendcan_ns.store(nanos_since_boot());

    // Don't send if older than 1 second
    if ((nanos_since_boot() - event.getLogMonoTime() < 1e9) && !fake_send) {
      panda->can_send(event.getSendcan());
    } else {
      LOGE("sendcan too old to send: %" PRIu64 ", %" PRIu64, nanos_since_boot(), event.getLogMonoTime());
    }
  }
}

// Receive-only CAN capture for a parked car (2026-11-23, Bluelink stop/start charging test). On CanListenRequest =
// seconds (default 600, 10..900; offroad, ignition off) leave power save for that window with safety NO_OUTPUT, so
// nothing is transmitted, and append every received frame on all buses to /data/can_listen/<local time>.csv
// (mono_ns,wall_ns,bus,address,data). Timestamps are per USB batch (pandad reads at 100 Hz). CanWake requests are
// refused while it runs (they transmit UDS). Ends early if the car starts; CanListenLast = "<path> <frames>".
//
// Charge listen (2026-11-24): while CanChargeListen is set (mqttd: parked and charging) the same receive-only window
// stays open with no recording and no end time, so the BMS/OBC frames on the ECAN reach mqttd for the whole charge.
// In power save the panda masks the bus-1 receive interrupt (power_saving.h), so a charging car was only seen by
// accident after a panda boot (harness re-init re-enables the IRQ without re-applying power save) until the first
// power-save toggle. Ends when the param is cleared or the car starts.
class CanListen {
public:
  bool active() const { return active_; }

  bool update(Panda *panda, uint64_t frame, bool is_onroad, bool ignition) {
    if (active_) {
      if (is_onroad || ignition) {
        stop(panda, "car started");
      } else if (nanos_since_boot() >= end_ns_) {
        stop(panda, "done");
      } else if (charge_ && frame % 100 == 0 && !params_.getBool("CanChargeListen")) {
        stop(panda, "charge listen cleared");
      }
      return active_;
    }
    if (frame % 100 != 0) {
      return false;
    }
    if (!is_onroad && !ignition && params_.getBool("CanChargeListen")) {
      panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
      panda->set_power_saving(false);
      active_ = true;
      charge_ = true;
      frames_ = 0;
      end_ns_ = UINT64_MAX;
      LOGW("can listen: charge listen start");
      return true;
    }
    const std::string req = params_.get("CanListenRequest");
    if (req.empty()) {
      return false;
    }
    params_.remove("CanListenRequest");
    if (is_onroad || ignition) {
      LOGW("can listen: request ignored, car is on");
      return false;
    }
    int secs = DEFAULT_S;
    try {
      secs = std::stoi(req);
    } catch (...) {
      secs = DEFAULT_S;
    }
    secs = std::clamp(secs, MIN_S, MAX_S);

    mkdir(DIR, 0775);
    char ts[32];
    const time_t now = time(nullptr);
    struct tm lt;
    localtime_r(&now, &lt);
    strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", &lt);
    path_ = std::string(DIR) + "/" + ts + ".csv";
    file_ = fopen(path_.c_str(), "w");
    if (file_ == nullptr) {
      LOGE("can listen: cannot open %s", path_.c_str());
      return false;
    }
    fprintf(file_, "mono_ns,wall_ns,bus,address,data\n");
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
    panda->set_power_saving(false);
    active_ = true;
    frames_ = 0;
    end_ns_ = nanos_since_boot() + uint64_t(secs) * 1000000000ULL;
    LOGW("can listen: start %d s -> %s", secs, path_.c_str());
    return true;
  }

  void log(const std::vector<can_frame> &frames) {
    if (!active_ || file_ == nullptr || frames.empty()) {
      return;
    }
    const uint64_t mono = nanos_since_boot();
    struct timespec w;
    clock_gettime(CLOCK_REALTIME, &w);
    const uint64_t wall = uint64_t(w.tv_sec) * 1000000000ULL + uint64_t(w.tv_nsec);
    for (const auto &f : frames) {
      fprintf(file_, "%" PRIu64 ",%" PRIu64 ",%ld,%ld,", mono, wall, f.src, f.address);
      for (unsigned char c : f.dat) {
        fprintf(file_, "%02x", c);
      }
      fputc('\n', file_);
    }
    frames_ += frames.size();
  }

private:
  static constexpr const char *DIR = "/data/can_listen";
  static constexpr int DEFAULT_S = 600;
  static constexpr int MIN_S = 10;
  static constexpr int MAX_S = 900;

  void stop(Panda *panda, const char *why) {
    active_ = false;
    if (file_ != nullptr) {
      fclose(file_);
      file_ = nullptr;
    }
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
    panda->set_power_saving(true);
    if (charge_) {
      charge_ = false;
      LOGW("can listen: charge listen %s", why);
      return;
    }
    params_.put("CanListenLast", path_ + " " + std::to_string(frames_));
    LOGW("can listen: %s, %" PRIu64 " frames -> %s", why, frames_, path_.c_str());
  }

  Params params_;
  bool active_ = false;
  bool charge_ = false;  // charge listen: no file, no end time
  FILE *file_ = nullptr;
  std::string path_;
  uint64_t frames_ = 0;
  uint64_t end_ns_ = 0;
};

// Ioniq 6 openpilot long, normal start (brake held, straight to Ready). Three limits (routes 2c6-2d2):
//  - the ADAS DRV (0x730, ECAN = bus 1) refuses communication control (0x28, NRC 0x22) once the car is Ready
//    (~1 s after ignition), and card only gets to it seconds later;
//  - the brake ECU latches "SCC permanent fault" (TCS ACCEnable 3, for the whole drive) when the SCC frames stop for
//    ~1.25 s after Ready (2d0, 2d2: Ready 0.9-1.0 s, fault 2.15-2.25 s). The ADAS DRV already sends 0x1A0 a few ms
//    after ignition, so muting it sooner does not help;
//  - card's first frames come at ~3 s even with its fast start.
// Route 2d6: switched off at ignition, the car then stayed pre-ready for 6 s (brake not registered on the first
// press) and the brake ECU faulted 3.35 s after ignition, still pre-ready; the starts that went straight to Ready
// (2d3, 2d5) were fine. So the session opens at ignition but the switch-off waits for the start button (power 3,
// accepted there: route 2d0, 0.80 s, ~0.4 s before Ready). If the car stays pre-ready long enough for card to start,
// card switches it off itself in pre-ready and sends at once (the old pre-ready procedure, routes 2c6-2cb).
// After the switch-off pandad fills the gap to card itself: it sets the car's safety mode and
// sends card's own standby frames (SCC not engaged, zero torque) until card's first sendcan. card writes those
// frames, the safety mode and their periods into /data/adas_early_off (card.py StandbyRecorder); the file's presence
// arms the switch-off, an empty file only switches off. Format, one per line:
//   safety <model> <param> <alternative experience> <param_sp>
//   tx <bus> <address> <period in 10 ms frames> <hex payload>
// Every payload is an HKG CAN-FD frame with CRC-16 in bytes 0-1 and an 8-bit counter in byte 2; the counter carries
// on from the ECU's last frame of the same address.
// Ignition edge (offroad): ELM327 safety, 10 03 every 100 ms until 50 03, tester present each second (ARMED) until
// power 3, then 28 03 01 until 68 03 or a refusal; then
// tester present until card has taken over (ControlsReady + 3 s; its CarController sends the same tester present).
// If card never comes, the tester present and the standby frames stop after MAX_HOLD and the ECU drops back to the
// default session after S3 (5 s), i.e. stock ADAS returns. Every step is logged with ms since ignition and the power
// state (2 pre-ready, 3 start button, 4 Ready), so a start can be judged from /data/log.
// Comma reboot while Ready: once card has taken over, the standby set and the tester present go into the panda's
// hold (panda board/adas_hold.h, armed HOLD_S). If the heartbeat is lost the panda keeps the car mode and sends them
// itself; pandad.py then skips the panda reset, and here RESUME keeps the car mode until card's first frame, clears
// the panda hold and arms it again once card has taken over.
class AdasEarlyOff {
public:
  bool holds_safety() const { return state_ != State::IDLE && state_ != State::DONE; }
  // the car safety mode is set by us: PandaSafety must not drop back to ELM327 on the onroad transition
  bool holds_car_mode() const { return car_mode_ && holds_safety(); }
  // the panda would hold the ADAS DRV off if the comma went away now: keep its car mode on exit
  bool hold_armed() const { return hold_armed_; }

  // before the main loop: a panda hold running means the comma rebooted while the car was Ready
  void resume_if_held(Panda *panda) {
    const auto st = panda->adas_hold_status();
    if (!st || (*st)[0] != 1) {
      return;
    }
    std::ifstream in(FLAG);
    have_standby_ = adas_standby::parse(in, safety_, txs_);
    start_ns_ = nanos_since_boot();
    resume_ns_ = start_ns_;
    tried_ = true;
    car_mode_ = true;
    feeding_ = false;
    feed_done_ = true;
    fed_ = 0;
    resume_frames_ = 0;
    state_ = State::RESUME;
    LOGW("adas early off: panda holds the ADAS DRV off after a reboot (%d s of %d, %d frames), waiting for card",
         (*st)[2], (*st)[1], (*st)[3]);
  }
  using Tx = adas_standby::Tx;

  void observe(const std::vector<can_frame> &frames) {
    if (state_ == State::IDLE || state_ == State::DONE) {
      return;
    }
    for (const auto &f : frames) {
      if (f.src != BUS) {
        continue;
      }
      if (f.address == 0x1A0) {
        last_1a0_ns_ = nanos_since_boot();
      }
      if (f.address == 0x35 && f.dat.size() > 16) {
        power_ = uint8_t(f.dat[16]);
      } else if (f.address == RX_ADDR && f.dat.size() >= 3) {
        on_response(f.dat);
      } else if (!feeding_ && f.dat.size() > 2) {
        for (auto &t : txs_) {
          if (t.bus == f.src && t.address == f.address) {
            t.counter = uint8_t(f.dat[2]);  // carry on from the ECU's counter
          }
        }
      }
    }
  }

  void update(Panda *panda, uint64_t frame, bool is_onroad, bool ignition) {
    if (state_ == State::RESUME) {
      resume_frames_++;
    }
    if (!ignition) {
      if (state_ == State::RESUME && resume_frames_ < 100) {
        return;  // no panda state read yet after the reboot
      }
      if (holds_safety()) {
        finish(panda, "ignition off");
      }
      if (!hold_cmds_.empty() || hold_armed_) {
        hold_cmds_.clear();
        hold_armed_ = false;
        panda->adas_hold_command(adas_standby::HOLD_CLEAR, 0, 0);
      }
      state_ = State::IDLE;
      tried_ = false;
      return;
    }
    pump_hold(panda);
    if (state_ == State::IDLE) {
      if (tried_ || is_onroad || frame % 10 != 0) {
        return;
      }
      tried_ = true;
      if (access(FLAG, F_OK) != 0) {
        return;
      }
      std::ifstream in(FLAG);
      have_standby_ = adas_standby::parse(in, safety_, txs_);
      panda->adas_hold_command(adas_standby::HOLD_CLEAR, 0, 0);  // last drive's hold, if any
      hold_armed_ = false;
      panda->set_power_saving(false);
      panda->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
      start_ns_ = nanos_since_boot();
      start_frame_ = frame;
      power_ = -1;
      last_1a0_ns_ = 0;
      onroad_frames_ = 0;
      car_mode_ = false;
      feeding_ = false;
      fed_ = 0;
      state_ = State::SESSION;
      LOGW("adas early off: ignition, start, %zu standby frames", have_standby_ ? txs_.size() : size_t(0));
      return;
    }
    // responses arrive in can_recv; the step timers start here, on the same loop iteration
    if (pending_comm_) {
      pending_comm_ = false;
      step_frame_ = frame;
    }
    if (pending_hold_) {
      pending_hold_ = false;
      step_frame_ = frame;
      ready_frame_ = 0;
    }
    const uint64_t n = frame - start_frame_;
    switch (state_) {
      case State::SESSION:
        if (n % 10 == 0) {
          send(panda, {0x02, 0x10, 0x03});
        }
        if (n >= SESSION_FRAMES) {
          finish(panda, "no session reply");
        }
        break;
      case State::ARMED:
        if (g_last_sendcan_ns.load() > start_ns_) {
          // card came first (car still pre-ready): its CarInterface switched the ECU off and it is sending already
          LOGW("adas early off: card sending at %.0f ms before the start button, power %d", ms(), power_);
          state_ = State::HOLD;
          step_frame_ = frame;
          ready_frame_ = 0;
          feed_done_ = true;
        } else if (power_ == 3 || power_ == 4) {
          LOGW("adas early off: start button at %.0f ms, power %d", ms(), power_);
          send(panda, {0x03, 0x28, 0x03, 0x01});
          state_ = State::COMM;
          comm_tries_ = 1;
          step_frame_ = frame;
        } else if (frame - step_frame_ >= ARMED_MAX_FRAMES) {
          finish(panda, "no start button");
        } else if ((frame - step_frame_) % 100 == 0) {
          send(panda, {0x02, 0x3e, 0x80});
        }
        break;
      case State::COMM:
        if ((frame - step_frame_) % 20 == 0) {
          if (comm_tries_++ >= 5) {
            finish(panda, "no 0x28 reply");
            break;
          }
          send(panda, {0x03, 0x28, 0x03, 0x01});
        }
        break;
      case State::RESUME:
        if (g_last_sendcan_ns.load() > resume_ns_) {
          panda->adas_hold_command(adas_standby::HOLD_CLEAR, 0, 0);
          LOGW("adas early off: card sending at %.0f ms after the reboot, panda hold cleared, power %d", ms(), power_);
          state_ = State::HOLD;
          step_frame_ = frame;
          ready_frame_ = 0;
        } else if (resume_frames_ >= RESUME_MAX_FRAMES) {
          finish(panda, "no card after the reboot");
        }
        break;
      case State::HOLD:
        feed(panda, frame);
        if ((frame - step_frame_) % 100 == 0) {
          send(panda, {0x02, 0x3e, 0x80});
        }
        // ControlsReady is cleared on the onroad transition: only trust it once onroad has lasted a second
        onroad_frames_ = is_onroad ? onroad_frames_ + 1 : 0;
        if (onroad_frames_ > 100 && frame % 10 == 0 && ready_frame_ == 0 && params_.getBool("ControlsReady")) {
          ready_frame_ = frame;
        }
        if (ready_frame_ != 0 && frame - ready_frame_ >= HANDOVER_FRAMES) {
          finish(panda, "card took over");
        } else if (frame - step_frame_ >= MAX_HOLD_FRAMES) {
          finish(panda, "card never took over, letting the ECU time out");
        }
        break;
      default:
        break;
    }
  }

private:
  enum class State { IDLE, SESSION, ARMED, COMM, HOLD, RESUME, DONE };
  static constexpr const char *FLAG = "/data/adas_early_off";
  static constexpr uint32_t TX_ADDR = 0x730;
  static constexpr uint32_t RX_ADDR = 0x738;
  static constexpr long BUS = 1;
  static constexpr uint64_t SESSION_FRAMES = 300;     // 3 s for the ECU to boot and answer
  static constexpr uint64_t ARMED_MAX_FRAMES = 60000;  // 10 min pre-ready
  static constexpr uint64_t HANDOVER_FRAMES = 300;    // keep sending 3 s after ControlsReady
  static constexpr uint64_t MAX_HOLD_FRAMES = 6000;   // 60 s
  static constexpr uint64_t QUIET_NS = 60000000ULL;   // 0x1A0 (20 ms period) gone for 60 ms: the ECU is really off
  static constexpr uint64_t RESUME_MAX_FRAMES = 12000;  // 120 s; the panda gives up after HOLD_S anyway
  static constexpr uint16_t HOLD_S = 90;               // comma boot ~20-40 s + card ~3 s
  static constexpr size_t HOLD_CMDS_PER_LOOP = 10;     // ~110 control writes, spread so CAN reads keep up

  void pump_hold(Panda *panda) {
    for (size_t i = 0; i < HOLD_CMDS_PER_LOOP && hold_idx_ < hold_cmds_.size(); i++, hold_idx_++) {
      const auto &c = hold_cmds_[hold_idx_];
      panda->adas_hold_command(c.request, c.param1, c.param2);
    }
    if (!hold_cmds_.empty() && hold_idx_ >= hold_cmds_.size()) {
      hold_cmds_.clear();
      const auto st = panda->adas_hold_status();
      hold_armed_ = st && (*st)[1] == HOLD_S;
      LOGW("adas early off: panda hold %s (%d s) for a comma reboot", hold_armed_ ? "armed" : "NOT armed",
           st ? (*st)[1] : -1);
    }
  }

  double ms() const { return (nanos_since_boot() - start_ns_) / 1e6; }

  // standby frames from the moment the ECU is quiet until card's first sendcan
  void feed(Panda *panda, uint64_t frame) {
    if (!have_standby_ || feed_done_) {
      return;
    }
    const uint64_t now = nanos_since_boot();
    if (!feeding_) {
      if (last_1a0_ns_ != 0 && now - last_1a0_ns_ < QUIET_NS) {
        return;  // a late ECU frame on a tx address would be a relay malfunction in car mode
      }
      panda->set_alternative_experience(uint16_t(safety_[2]), uint16_t(safety_[3]));
      panda->set_safety_model(cereal::CarParams::SafetyModel(safety_[0]), uint16_t(safety_[1]));
      car_mode_ = true;
      feeding_ = true;
      feed_frame_ = frame;
      feed_ns_ = now;
      LOGW("adas early off: standby frames from %.0f ms, power %d, safety %u/%u", ms(), power_, safety_[0], safety_[1]);
    }
    if (g_last_sendcan_ns.load() > feed_ns_) {
      feeding_ = false;
      feed_done_ = true;
      LOGW("adas early off: card sending at %.0f ms, power %d, %" PRIu64 " standby frames sent", ms(), power_, fed_);
      return;
    }
    MessageBuilder msg;
    std::vector<Tx *> due;
    for (auto &t : txs_) {
      if ((frame - feed_frame_) % t.period == 0) {
        due.push_back(&t);
      }
    }
    if (due.empty()) {
      return;
    }
    auto frames = msg.initEvent().initSendcan(due.size());
    for (size_t i = 0; i < due.size(); i++) {
      adas_standby::advance(*due[i]);
      frames[i].setAddress(due[i]->address);
      frames[i].setSrc(due[i]->bus);
      frames[i].setDat(kj::arrayPtr(due[i]->dat.data(), due[i]->dat.size()));
    }
    panda->can_send(frames.asReader());
    fed_ += due.size();
  }

  void send(Panda *panda, std::initializer_list<uint8_t> uds) {
    std::array<uint8_t, 8> dat{};
    std::copy(uds.begin(), uds.end(), dat.begin());
    MessageBuilder msg;
    auto frames = msg.initEvent().initSendcan(1);
    frames[0].setAddress(TX_ADDR);
    frames[0].setSrc(BUS);
    frames[0].setDat(kj::arrayPtr(dat.data(), dat.size()));
    panda->can_send(frames.asReader());
  }

  void on_response(const std::string &dat) {
    const auto d = [&dat](size_t i) { return uint8_t(dat[i]); };
    const uint8_t sid = d(1);
    if (state_ == State::SESSION && sid == 0x50 && d(2) == 0x03) {
      LOGW("adas early off: session at %.0f ms, power %d, waiting for the start button", ms(), power_);
      state_ = State::ARMED;
      pending_hold_ = false;
      pending_comm_ = true;  // ARMED's tester present timer starts on the next loop
    } else if (state_ == State::COMM && sid == 0x68 && d(2) == 0x03) {
      LOGW("adas early off: switched off at %.0f ms, power %d", ms(), power_);
      state_ = State::HOLD;
      pending_hold_ = true;
      feed_done_ = false;
    } else if (sid == 0x7f && dat.size() >= 4) {
      LOGW("adas early off: NRC 0x%02x to 0x%02x at %.0f ms, power %d", d(3), d(2), ms(), power_);
      if (d(3) != 0x78 && state_ == State::COMM && d(2) == 0x28) {
        // e.g. 0x22: the car is Ready already. Nothing is held, the session times out and the ECU stays on.
        LOGW("adas early off: refused, ECU left on");
        state_ = State::DONE;
      }
    }
  }

  void finish(Panda *panda, const char *why) {
    const double since_1a0 = last_1a0_ns_ == 0 ? -1.0 : (nanos_since_boot() - last_1a0_ns_) / 1e6;
    LOGW("adas early off: %s at %.0f ms, power %d, 0x1A0 last seen %.0f ms ago, %" PRIu64 " standby frames",
         why, ms(), power_, since_1a0, fed_);
    if (car_mode_ && feeding_) {
      // card never came: back to the pre-card mode, PandaSafety sets the car mode once card is ready
      panda->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    }
    if (std::string(why) == "card took over" && have_standby_) {
      hold_cmds_ = adas_standby::hold_commands(txs_, HOLD_S);
      hold_idx_ = 0;
      if (hold_cmds_.empty()) {
        LOGW("adas early off: standby set too large for the panda hold");
      }
    } else if (state_ == State::RESUME) {
      panda->adas_hold_command(adas_standby::HOLD_CLEAR, 0, 0);
    }
    feeding_ = false;
    car_mode_ = false;
    state_ = State::DONE;  // pandad's own logic picks the safety mode again (NO_OUTPUT offroad, ELM327/car mode onroad)
  }

  Params params_;
  State state_ = State::IDLE;
  bool tried_ = false;
  bool pending_comm_ = false;
  bool pending_hold_ = false;
  bool have_standby_ = false;
  bool car_mode_ = false;
  bool feeding_ = false;
  bool feed_done_ = false;
  bool hold_armed_ = false;
  std::vector<adas_standby::HoldCmd> hold_cmds_;
  size_t hold_idx_ = 0;
  uint64_t resume_ns_ = 0;
  uint64_t resume_frames_ = 0;
  std::array<uint32_t, 4> safety_{};
  std::vector<Tx> txs_;
  int power_ = -1;
  int comm_tries_ = 0;
  uint64_t fed_ = 0;
  uint64_t start_ns_ = 0;
  uint64_t last_1a0_ns_ = 0;
  uint64_t start_frame_ = 0;
  uint64_t step_frame_ = 0;
  uint64_t ready_frame_ = 0;
  uint64_t onroad_frames_ = 0;
  uint64_t feed_frame_ = 0;
  uint64_t feed_ns_ = 0;
};

void can_recv(Panda *panda, PubMaster *pm, CanListen *listen = nullptr, AdasEarlyOff *adas = nullptr) {
  static std::vector<can_frame> raw_can_data;
  {
    raw_can_data.clear();
    bool valid = panda->can_receive(raw_can_data);
    if (listen != nullptr) {
      listen->log(raw_can_data);
    }
    if (adas != nullptr) {
      adas->observe(raw_can_data);
    }

    MessageBuilder msg;
    auto evt = msg.initEvent();
    evt.setValid(valid);
    auto canData = evt.initCan(raw_can_data.size());
    for (size_t i = 0; i < raw_can_data.size(); ++i) {
      canData[i].setAddress(raw_can_data[i].address);
      canData[i].setDat(kj::arrayPtr((uint8_t*)raw_can_data[i].dat.data(), raw_can_data[i].dat.size()));
      canData[i].setSrc(raw_can_data[i].src);
    }
    pm->send("can", msg);
  }
}

void fill_panda_state(cereal::PandaState::Builder &ps, cereal::PandaState::PandaType hw_type, const health_t &health) {
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);
  ps.setUptime(health.uptime_pkt);
  ps.setSafetyTxBlocked(health.safety_tx_blocked_pkt);
  ps.setSafetyRxInvalid(health.safety_rx_invalid_pkt);
  ps.setIgnitionLine((health.flags_pkt & HEALTH_FLAG_IGNITION_LINE) != 0U);
  ps.setIgnitionCan((health.flags_pkt & HEALTH_FLAG_IGNITION_CAN) != 0U);
  ps.setControlsAllowed((health.flags_pkt & HEALTH_FLAG_CONTROLS_ALLOWED) != 0U);
  ps.setTxBufferOverflow(health.tx_buffer_overflow_pkt);
  ps.setRxBufferOverflow(health.rx_buffer_overflow_pkt);
  ps.setPandaType(hw_type);
  ps.setSafetyModel(cereal::CarParams::SafetyModel(health.safety_mode_pkt));
  ps.setSafetyParam(health.safety_param_pkt);
  ps.setFaultStatus(cereal::PandaState::FaultStatus(health.fault_status_pkt));
  ps.setPowerSaveEnabled((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U);
  ps.setHeartbeatLost((health.flags_pkt & HEALTH_FLAG_HEARTBEAT_LOST) != 0U);
  ps.setAlternativeExperience(health.alternative_experience_pkt);
  ps.setHarnessStatus(cereal::PandaState::HarnessStatus(health.car_harness_status_pkt));
  ps.setInterruptLoad(health.interrupt_load_pkt / 255.0f);
  ps.setFanPower(health.fan_power);
  ps.setSafetyRxChecksInvalid((health.flags_pkt & HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID) != 0U);
  ps.setNmiReset((health.flags_pkt & HEALTH_FLAG_NMI_RESET) != 0U);
  ps.setHardfaultReset((health.flags_pkt & HEALTH_FLAG_HARDFAULT_RESET) != 0U);
  ps.setSpiErrorCount(health.spi_error_count_pkt);
  ps.setSbu1Voltage(health.sbu1_voltage_mV / 1000.0f);
  ps.setSbu2Voltage(health.sbu2_voltage_mV / 1000.0f);
  ps.setSoundOutputLevel(health.sound_output_level_pkt);
  ps.setControlsAllowedLateral(health.controls_allowed_sp_pkt & 1);
  ps.setControlsAllowedLongitudinal((health.controls_allowed_sp_pkt >> 1) & 1);
}

void fill_panda_can_state(cereal::PandaState::PandaCanState::Builder &cs, const can_health_t &can_health) {
  cs.setBusOff((bool)can_health.bus_off);
  cs.setBusOffCnt(can_health.bus_off_cnt);
  cs.setErrorWarning((bool)can_health.error_warning);
  cs.setErrorPassive((bool)can_health.error_passive);
  cs.setLastError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_error));
  cs.setLastStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_stored_error));
  cs.setLastDataError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_error));
  cs.setLastDataStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_stored_error));
  cs.setReceiveErrorCnt(can_health.receive_error_cnt);
  cs.setTransmitErrorCnt(can_health.transmit_error_cnt);
  cs.setTotalErrorCnt(can_health.total_error_cnt);
  cs.setTotalTxLostCnt(can_health.total_tx_lost_cnt);
  cs.setTotalRxLostCnt(can_health.total_rx_lost_cnt);
  cs.setTotalTxCnt(can_health.total_tx_cnt);
  cs.setTotalRxCnt(can_health.total_rx_cnt);
  cs.setTotalFwdCnt(can_health.total_fwd_cnt);
  cs.setCanSpeed(can_health.can_speed);
  cs.setCanDataSpeed(can_health.can_data_speed);
  cs.setCanfdEnabled(can_health.canfd_enabled);
  cs.setBrsEnabled(can_health.brs_enabled);
  cs.setCanfdNonIso(can_health.canfd_non_iso);
  cs.setIrq0CallRate(can_health.irq0_call_rate);
  cs.setIrq1CallRate(can_health.irq1_call_rate);
  cs.setIrq2CallRate(can_health.irq2_call_rate);
  cs.setCanCoreResetCnt(can_health.can_core_reset_cnt);
}

std::optional<bool> send_panda_states(PubMaster *pm, Panda *panda, bool is_onroad, bool spoofing_started, bool always_offroad, bool can_wake_active) {
  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto pss = evt.initPandaStates(1);

  auto health_opt = panda->get_state();
  if (!health_opt) {
    return std::nullopt;
  }

  health_t health = *health_opt;

  std::array<can_health_t, PANDA_CAN_CNT> can_health{};
  for (uint32_t i = 0; i < PANDA_CAN_CNT; i++) {
    auto can_health_opt = panda->get_can_state(i);
    if (!can_health_opt) {
      return std::nullopt;
    }
    can_health[i] = *can_health_opt;
  }

  if (spoofing_started) {
    health.flags_pkt |= HEALTH_FLAG_IGNITION_LINE;
  }

  bool ignition_local = ((health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U) && !always_offroad;

  // Make sure CAN buses are live: safety_setter_thread does not work if Panda CAN are silent and there is only one other CAN node
  if (health.safety_mode_pkt == (uint8_t)(cereal::CarParams::SafetyModel::SILENT)) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  // a CanWake window (offroad, ignition off) keeps the transceivers up and ELM327 safety until it ends
  bool power_save_desired = !ignition_local && !can_wake_active;
  if (((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U) != power_save_desired) {
    panda->set_power_saving(power_save_desired);
  }

  // set safety mode to NO_OUTPUT when car is off or we're not onroad. ELM327 is an alternative if we want to leverage athenad/connect
  bool should_close_relay = !ignition_local || !is_onroad;
  if (should_close_relay && !can_wake_active && (health.safety_mode_pkt != (uint8_t)(cereal::CarParams::SafetyModel::NO_OUTPUT))) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  auto ps = pss[0];
  fill_panda_state(ps, panda->hw_type, health);

  auto cs = std::array{ps.initCanState0(), ps.initCanState1(), ps.initCanState2()};
  for (uint32_t j = 0; j < PANDA_CAN_CNT; j++) {
    fill_panda_can_state(cs[j], can_health[j]);
  }

  // Convert faults bitset to capnp list
  // bits above the last fault type would leave unset entries, which read as relayMalfunction
  std::bitset<sizeof(health.faults_pkt) * 8> fault_bits(health.faults_pkt & ((2U << size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY)) - 1U));
  auto faults = ps.initFaults(fault_bits.count());

  size_t j = 0;
  for (size_t f = size_t(cereal::PandaState::FaultType::RELAY_MALFUNCTION);
       f <= size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY); f++) {
    if (fault_bits.test(f)) {
      faults.set(j, cereal::PandaState::FaultType(f));
      j++;
    }
  }

  pm->send("pandaStates", msg);
  return ignition_local;
}

void send_peripheral_state(Panda *panda, PubMaster *pm) {
  auto health_opt = panda->get_state();
  if (!health_opt) {
    return;
  }

  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();

  auto ps = evt.initPeripheralState();
  ps.setPandaType(panda->hw_type);

  health_t health = *health_opt;
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);

  uint16_t fan_speed_rpm = panda->get_fan_speed();
  ps.setFanSpeedRpm(fan_speed_rpm);

  pm->send("peripheralState", msg);
}

std::optional<bool> process_panda_state(Panda *panda, PubMaster *pm, bool engaged, bool engaged_mads, bool is_onroad, bool spoofing_started,
                                        bool always_offroad, bool can_wake_active) {
  auto ignition_opt = send_panda_states(pm, panda, is_onroad, spoofing_started, always_offroad, can_wake_active);
  if (!ignition_opt) {
    LOGE("Failed to get ignition_opt");
    return std::nullopt;
  }

  panda->send_heartbeat(engaged, engaged_mads);
  return ignition_opt;
}

// Offroad CAN wake for mqttd's charge-cable probe. A parked Ioniq 6 sleeps its buses, so a cable plugged in later
// is never reported. On CanWakeRequest (offroad, ignition off) leave power save, switch to ELM327 safety (it only
// passes 8-byte diagnostic frames such as 0x7DF) and send UDS session control + tester present on buses 0 and 1
// for 3 s, then hold 10 s so the car's periodic status frames (0x405 plug state, 5 Hz) are received. Measured
// 2026-11-09: the car answers within 0.2 s. Ends early if the car starts.
class CanWake {
public:
  // true while a wake window is active
  bool update(Panda *panda, uint64_t frame, bool is_onroad, bool ignition, bool listening = false) {
    if (active_) {
      if (is_onroad || ignition) {
        active_ = false;
        LOGW("can wake: car started, window ended");
        return false;
      }
      const uint64_t n = frame - start_;
      if (n < SEND_FRAMES && n % 5 == 0) {
        send(panda);
      }
      if (n >= WINDOW_FRAMES) {
        active_ = false;
        panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
        panda->set_power_saving(true);
        LOGW("can wake: done");
      }
      return active_;
    }
    if (frame % 100 != 0 || !params_.getBool("CanWakeRequest")) {
      return false;
    }
    params_.remove("CanWakeRequest");
    if (listening) {
      LOGW("can wake: request ignored, a receive-only CAN listen is running");
      return false;
    }
    if (is_onroad || ignition) {
      LOGW("can wake: request ignored, car is on");
      return false;
    }
    panda->set_power_saving(false);
    panda->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    active_ = true;
    start_ = frame;
    LOGW("can wake: start");
    return true;
  }

private:
  static constexpr uint64_t SEND_FRAMES = 300;     // 3 s at 100 Hz
  static constexpr uint64_t WINDOW_FRAMES = 1300;  // + 10 s listening

  void send(Panda *panda) {
    static const std::array<std::array<uint8_t, 8>, 2> uds = {{
      {0x02, 0x10, 0x01, 0, 0, 0, 0, 0},  // diagnostic session control, default session
      {0x02, 0x3e, 0x80, 0, 0, 0, 0, 0},  // tester present, no response
    }};
    MessageBuilder msg;
    auto frames = msg.initEvent().initSendcan(4);
    int i = 0;
    for (uint8_t bus : {0, 1}) {
      for (const auto &dat : uds) {
        auto f = frames[i++];
        f.setAddress(0x7DF);
        f.setSrc(bus);
        f.setDat(kj::arrayPtr(dat.data(), dat.size()));
      }
    }
    panda->can_send(frames.asReader());
  }

  Params params_;
  bool active_ = false;
  uint64_t start_ = 0;
};

void process_peripheral_state(Panda *panda, PubMaster *pm, bool no_fan_control, bool is_onroad) {
  static Params params;
  static SubMaster sm({"deviceState", "cabinCameraState"});

  static uint64_t last_cabin_camera_t = 0;
  static uint16_t prev_fan_speed = 999;
  static int ir_pwr = 0;
  static int prev_ir_pwr = 999;
  static uint32_t prev_frame_id = UINT32_MAX;
  static bool driver_view = false;
  static bool not_car = false;
  static bool not_car_checked = false;

  // TODO: can we merge these?
  static FirstOrderFilter integ_lines_filter(0, 30.0, 0.05);
  static FirstOrderFilter integ_lines_filter_driver_view(0, 5.0, 0.05);

  {
    sm.update(0);
    if (sm.updated("deviceState") && !no_fan_control) {
      // Fan speed
      uint16_t fan_speed = sm["deviceState"].getDeviceState().getFanSpeedPercentDesired();
      if (fan_speed != prev_fan_speed || sm.frame % 100 == 0) {
        panda->set_fan_speed(fan_speed);
        prev_fan_speed = fan_speed;
      }
    }

    if (sm.updated("cabinCameraState")) {
      auto event = sm["cabinCameraState"];
      int cur_integ_lines = event.getCabinCameraState().getIntegLines();

      // reset the filter when camerad restarts
      if (event.getCabinCameraState().getFrameId() < prev_frame_id) {
        integ_lines_filter.reset(0);
        integ_lines_filter_driver_view.reset(0);
        driver_view = params.getBool("IsDriverViewEnabled");
      }
      prev_frame_id = event.getCabinCameraState().getFrameId();

      cur_integ_lines = (driver_view ? integ_lines_filter_driver_view : integ_lines_filter).update(cur_integ_lines);
      last_cabin_camera_t = event.getLogMonoTime();

      if (cur_integ_lines <= CUTOFF_IL) {
        ir_pwr = 0;
      } else if (cur_integ_lines > SATURATE_IL) {
        ir_pwr = 100;
      } else {
        ir_pwr = 100 * (cur_integ_lines - CUTOFF_IL) / (SATURATE_IL - CUTOFF_IL);
      }
    }

    // Disable IR on input timeout or when requested offroad.
    if (nanos_since_boot() - last_cabin_camera_t > 1e9 || (!is_onroad && params.getBool("DisableDriverCameraIR"))) {
      ir_pwr = 0;
    }

    // turn off IR leds if body
    if (!not_car_checked && is_onroad) {
      std::string cp_bytes = params.get("CarParams");
      if (cp_bytes.size() > 0) {
        AlignedBuffer aligned_buf;
        capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
        cereal::CarParams::Reader CP = cmsg.getRoot<cereal::CarParams>();
        not_car = CP.getNotCar();
        not_car_checked = true;
      }
    }
    if (not_car) {
      ir_pwr = 0;
    }

    if (ir_pwr != prev_ir_pwr || sm.frame % 100 == 0) {
      int16_t ir_panda = util::map_val(ir_pwr, 0, 100, 0, MAX_IR_PANDA_VAL);
      panda->set_ir_pwr(ir_panda);
      Hardware::set_ir_power(ir_pwr);
      prev_ir_pwr = ir_pwr;
    }
  }
}

void pandad_run(Panda *panda) {
  const bool no_fan_control = getenv("NO_FAN_CONTROL") != nullptr;
  const bool spoofing_started = getenv("STARTED") != nullptr;
  const bool fake_send = getenv("FAKESEND") != nullptr;

  // Start helper thread for event-driven sendcan.
  std::thread send_thread(can_send_thread, panda, fake_send);

  RateKeeper rk("pandad", 100);
  SubMaster sm({"selfdriveState", "deviceState", "selfdriveStateSP"});
  PubMaster pm({"can", "pandaStates", "peripheralState"});
  PandaSafety panda_safety(panda);
  bool engaged = false;
  bool engaged_mads = false;
  bool is_onroad = false;
  bool always_offroad = false;
  bool ignition = false;
  bool can_wake_active = false;
  CanWake can_wake;
  CanListen can_listen;
  AdasEarlyOff adas_early_off;
  adas_early_off.resume_if_held(panda);

  // Main loop: receive CAN first, then process lower priority panda and peripheral state.
  while (!do_exit) {
    can_recv(panda, &pm, &can_listen, &adas_early_off);

    // Process peripheral state at 20 Hz
    if (rk.frame() % 5 == 0) {
      process_peripheral_state(panda, &pm, no_fan_control, is_onroad);
    }

    // Process panda state at 10 Hz
    if (rk.frame() % 10 == 0) {
      sm.update(0);
      engaged = sm.allAliveAndValid({"selfdriveState"}) && sm["selfdriveState"].getSelfdriveState().getEnabled();
      if (sm.updated("deviceState")) {
        is_onroad = sm["deviceState"].getDeviceState().getStarted();
      }
      engaged_mads = process_mads_heartbeat(&sm);
      always_offroad = panda_safety.getOffroadMode();
      if (auto ign = process_panda_state(panda, &pm, engaged, engaged_mads, is_onroad, spoofing_started, always_offroad,
                                          can_wake_active || can_listen.active() || adas_early_off.holds_safety())) {
        ignition = *ign;
      }
      panda_safety.configureSafetyMode(is_onroad, adas_early_off.holds_car_mode());
    }

    can_wake_active = can_wake.update(panda, rk.frame(), is_onroad, ignition, can_listen.active());
    can_listen.update(panda, rk.frame(), is_onroad, ignition);
    adas_early_off.update(panda, rk.frame(), is_onroad, ignition);

    // Send out peripheralState at 2Hz
    if (rk.frame() % 50 == 0) {
      send_peripheral_state(panda, &pm);
    }

    // Forward logs from panda to cloudlog if available
    std::string log = panda->serial_read();
    if (!log.empty()) {
      if (log.find("Register 0x") != std::string::npos) {
        // Log register divergent faults as errors
        LOGE("%s", log.c_str());
      } else {
        LOGD("%s", log.c_str());
      }
    }

    rk.keepTime();
  }

  // Close relay on exit to prevent a fault. Not with an armed ADAS DRV hold (comma reboot while the Ioniq 6 is
  // Ready): the panda keeps the car mode and the ADAS DRV muted, NO_OUTPUT would let it come back.
  if (is_onroad && !engaged && !adas_early_off.hold_armed()) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  send_thread.join();
}

void pandad_main_thread(std::string serial) {
  if (serial.empty()) {
    auto serials = Panda::list();

    if (serials.empty()) {
      LOGW("no pandas found, exiting");
      return;
    }
    serial = serials[0];
  }

  LOGW("connecting to panda: %s", serial.c_str());

  Panda *panda = nullptr;
  while (!do_exit) {
    panda = connect(serial);
    if (panda) break;
    util::sleep_for(100);
  }

  if (!do_exit) {
    LOGW("connected to panda");
    pandad_run(panda);
  }

  delete panda;
}
