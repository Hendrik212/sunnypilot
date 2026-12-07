#!/usr/bin/env python3
import time
import datetime

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL, Ratekeeper
from openpilot.common.utils import strip_deprecated_keys
from collections import defaultdict

from openpilot.system.mqttd import mqttd
from openpilot.system.mqttd.car_cache import CarStatusCache
from openpilot.system.mqttd.battery_temp import BatteryTempTracker
from opendbc.car.hyundai import mqtt
from openpilot.common.hardware import HARDWARE
from openpilot.common.params import Params
from openpilot.system.hardware.power_monitoring import VBATT_PAUSE_CHARGING

# hardwared compares a low-passed car voltage against the shutdown threshold,
# not the instantaneous reading (power_monitoring.CAR_VOLTAGE_LOW_PASS_K, 45s).
# Mirror that here so the published value matches what actually triggers shutdown.
CAR_VOLTAGE_LOW_PASS_TAU_S = 45.0

# Cable probe: a parked car sleeps its CAN buses, so a cable plugged in later is never seen. pandad wakes the
# car on CanWakeRequest (see CanWake in pandad.cc) so the 0x405 plug state is read again.
CABLE_PROBE_INTERVAL_S = 3600.
CABLE_PROBE_MIN_VOLTAGE = 12.0  # above the comma's own 11.8 V cutoff: never drain a weak 12 V battery


CAN_LISTEN_DEFAULT_S = 600
CAN_LISTEN_RANGE_S = (10, 900)  # pandad clamps to the same range


def listen_seconds(payload) -> int:
  """Listen window from the MQTT payload: a number of seconds, anything else = the default."""
  try:
    secs = int(float(payload))
  except (TypeError, ValueError):
    secs = CAN_LISTEN_DEFAULT_S
  return min(max(secs, CAN_LISTEN_RANGE_S[0]), CAN_LISTEN_RANGE_S[1])


def should_probe_cable(mqtt_connected, onroad, connector_connected, car_voltage, last_probe, now, charge_listen=False):
  """Wake the parked car to read the plug state: only with the broker reachable (car at home), offroad, when the
  cable is not known to be plugged in (unplugged, or unknown after a reboot), at most hourly, on a healthy 12 V.
  Never during a charge listen: the wake transmits and pandad refuses it then anyway."""
  return (mqtt_connected and not onroad and not charge_listen and connector_connected is not True and car_voltage is not None
          and car_voltage >= CABLE_PROBE_MIN_VOLTAGE and now - last_probe >= CABLE_PROBE_INTERVAL_S)


# Charging seen from the 12 V rail. Parked, the panda sits in power save and only delivers CAN in the hourly wake window,
# so a charge that starts between two probes shows up as "idle, 0 kW". While AC charging the DC-DC converter holds the
# 12 V rail at 14.3-14.5 V (Nov 20: 14.3-14.5 V during a 2.5 kW charge), a parked car on its own sits at 12-12.8 V.
CHARGE_12V_ON = 13.8   # filtered volts: charging once above this for CHARGE_12V_HOLD_S
CHARGE_12V_OFF = 13.4  # and not any more below this (hysteresis)
CHARGE_12V_HOLD_S = 30.


class ChargeFrom12V:
  """Charging inferred from the filtered 12 V rail while parked with no live BMS frames. Power and current stay
  unknown: only the fact that the DC-DC converter is running. A 12 V top-up of a low battery looks the same."""
  def __init__(self):
    self.active = False
    self.above_since = None

  def update(self, now, offroad, awake, car_voltage_filtered):
    if not offroad or awake or car_voltage_filtered is None:
      self.active, self.above_since = False, None
      return False
    if car_voltage_filtered >= CHARGE_12V_ON:
      if self.above_since is None:
        self.above_since = now
      if now - self.above_since >= CHARGE_12V_HOLD_S:
        self.active = True
    else:
      self.above_since = None
      if car_voltage_filtered < CHARGE_12V_OFF:
        self.active = False
    return self.active


class ChargeListen:
  """Whether pandad should hold a receive-only CAN window open (CanChargeListen, see CanListen in pandad.cc): parked and
  charging. Charging = the 12 V rail held up by the DC-DC converter (same thresholds as ChargeFrom12V, but independent
  of the live frames this window brings, else it would switch itself off), or live frames saying the cable is plugged
  in (keeps it through a charge at a lower DC-DC voltage). A stale plugged state from a sleeping car does not count."""
  def __init__(self):
    self.active = False
    self.v_charging = False
    self.above_since = None

  def update(self, now, offroad, awake, connector_connected, car_voltage_filtered):
    if not offroad:
      self.active, self.v_charging, self.above_since = False, False, None
      return False
    if car_voltage_filtered is not None and car_voltage_filtered >= CHARGE_12V_ON:
      if self.above_since is None:
        self.above_since = now
      if now - self.above_since >= CHARGE_12V_HOLD_S:
        self.v_charging = True
    else:
      self.above_since = None
      if car_voltage_filtered is None or car_voltage_filtered < CHARGE_12V_OFF:
        self.v_charging = False
    self.active = self.v_charging or (awake and connector_connected is True)
    return self.active


#f = open("mqtt_status_log.txt", "w")

def live_or(value, awake, idle):
  """A live charging value while the car is awake and it has been read, else the not-charging value."""
  return value if awake and value is not None and value >= 0 else idle


def format_time(minutes):
  """Convert minutes to HH:MM format. Returns None if minutes < 0."""
  if minutes < 0:
    return None
  hours = minutes // 60
  mins = minutes % 60
  return f"{hours:02d}:{mins:02d}"

def get_device_info():
  """Build device info for HA discovery."""
  client_id = mqttd.client_id()
  return {
    "identifiers": [client_id],
    "name": "Ioniq 6",
    "manufacturer": "comma.ai",
    "model": HARDWARE.get_device_type(),
    "sw_version": "openpilot"
  }

def publish_sensor_discovery(pm, sensor_name, device_info, config_prefix):
  """Publish discovery config for a single sensor."""
  client_id = mqttd.client_id()
  # Fix: Use underscores instead of slashes in topic (HA requirement)
  unique_id = f"openpilot_{client_id}_{sensor_name}"
  object_id = f"openpilot_{client_id}_{sensor_name}"

  sensors = {
    "battery_level": {
      "name": "Battery Level",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.battery_level }}",
      "unit_of_measurement": "%",
      "device_class": "battery",
    },
    "range": {
      "name": "Range",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.range }}",
      "unit_of_measurement": "km",
      "device_class": "distance",
    },
    "pack_voltage": {
      "name": "Pack Voltage",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.pack_voltage }}",
      "unit_of_measurement": "V",
      "device_class": "voltage",
    },
    "charging_current": {
      "name": "Charging Current",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charging_current }}",
      "unit_of_measurement": "A",
      "device_class": "current",
    },
    "charging_power": {
      "name": "Charging Power",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charging_power }}",
      "unit_of_measurement": "kW",
      "device_class": "power",
    },
    "charging_time_remaining": {
      "name": "Charging Time Remaining",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charging_time_remaining }}",
      "icon": "mdi:clock",
    },
    "charging_status": {
      "name": "Charging Status",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charging_status }}",
      "icon": "mdi:ev-station",
    },
    "charge_limit_ac": {
      "name": "Charge Limit AC",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charge_limit_ac }}",
      "unit_of_measurement": "%",
      "icon": "mdi:battery-charging-80",
    },
    "charge_limit_dc": {
      "name": "Charge Limit DC",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.charge_limit_dc }}",
      "unit_of_measurement": "%",
      "icon": "mdi:battery-charging-high",
    },
    "ac_power_limit_pct": {
      "name": "AC Power Limit",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.ac_power_limit_pct }}",
      "unit_of_measurement": "%",
      "icon": "mdi:flash",
    },
    "ac_current_limit": {
      "name": "AC Current Limit",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.ac_current_limit }}",
      "icon": "mdi:current-ac",
    },
    "car_voltage": {
      "name": "12V Battery Voltage",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.car_voltage }}",
      "unit_of_measurement": "V",
      "device_class": "voltage",
      "state_class": "measurement",
      "suggested_display_precision": 2,
    },
    "car_voltage_filtered": {
      "name": "12V Battery Voltage (Filtered)",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.car_voltage_filtered }}",
      "unit_of_measurement": "V",
      "device_class": "voltage",
      "state_class": "measurement",
      "suggested_display_precision": 2,
      "icon": "mdi:sine-wave",
    },
    "car_data_time": {
      "name": "Car Data Time",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.car_data_time }}",
      "device_class": "timestamp",
      "icon": "mdi:clock-check-outline",
    },
    "low_voltage_shutdown_threshold": {
      "name": "Low Voltage Shutdown Threshold",
      "state_topic": "openpilot/car_status",
      "value_template": "{{ value_json.low_voltage_shutdown_threshold }}",
      "unit_of_measurement": "V",
      "device_class": "voltage",
      "suggested_display_precision": 2,
      "icon": "mdi:power-plug-off",
    },
  }

  if sensor_name not in sensors:
    return

  config = sensors[sensor_name].copy()
  config["unique_id"] = unique_id
  config["device"] = device_info
  config["availability_topic"] = f"openpilot/{client_id}/availability"
  config["payload_available"] = "online"
  config["payload_not_available"] = "offline"

  # Fix: Use underscores instead of slashes (HA discovery format requirement)
  topic = f"homeassistant/sensor/{object_id}/config"
  mqttd.publish(pm, topic, config, qos=1, retain=True)

def publish_binary_sensor_discovery(pm, sensor_name, device_info, config_prefix):
  """Publish discovery config for a single binary sensor."""
  client_id = mqttd.client_id()
  unique_id = f"openpilot_{client_id}_{sensor_name}"
  object_id = f"openpilot_{client_id}_{sensor_name}"

  binary_sensors = {
    "connector_connected": {
      "name": "Connector Connected",
      "state_topic": "openpilot/car_status",
      # null (no 0x405 seen since boot) -> 'None' = unknown in HA, not unplugged
      "value_template": "{{ 'ON' if value_json.connector_connected == true else ('OFF' if value_json.connector_connected == false else 'None') }}",
      "device_class": "plug",
    },
    "charging_inferred": {
      "name": "Charging Inferred From 12V",
      "state_topic": "openpilot/car_status",
      # parked, no BMS frames: the 12 V rail at DC-DC level says the car is charging, power unknown (reads 0)
      "value_template": "{{ 'ON' if value_json.charging_inferred == true else 'OFF' }}",
      "icon": "mdi:ev-station",
    },
  }

  if sensor_name not in binary_sensors:
    return

  config = binary_sensors[sensor_name].copy()
  config["unique_id"] = unique_id
  config["device"] = device_info
  config["availability_topic"] = f"openpilot/{client_id}/availability"
  config["payload_available"] = "online"
  config["payload_not_available"] = "offline"

  topic = f"homeassistant/binary_sensor/{object_id}/config"
  mqttd.publish(pm, topic, config, qos=1, retain=True)

def publish_button_discovery(pm, button_name, device_info, config_prefix):
  """Publish discovery config for a single button."""
  client_id = mqttd.client_id()
  unique_id = f"openpilot_{client_id}_{button_name}"
  object_id = f"openpilot_{client_id}_{button_name}"

  buttons = {
    "wake_can_bus": {
      "name": "Wake CAN Bus",
      "command_topic": "openpilot/command/wake",
      "payload_press": "PRESS",
      "icon": "mdi:car-electric",
    },
    "listen_can_bus": {
      "name": "Listen CAN Bus (10 min, receive only)",
      "command_topic": "openpilot/command/listen",
      "payload_press": "600",
      "icon": "mdi:ear-hearing",
    },
  }

  if button_name not in buttons:
    return

  config = buttons[button_name].copy()
  config["unique_id"] = unique_id
  config["device"] = device_info
  config["availability_topic"] = f"openpilot/{client_id}/availability"
  config["payload_available"] = "online"
  config["payload_not_available"] = "offline"

  topic = f"homeassistant/button/{object_id}/config"
  mqttd.publish(pm, topic, config, qos=1, retain=True)

def publish_ha_discovery(pm, count, config_prefix):
  """Publish discovery configs for all sensors."""
  device_info = get_device_info()
  sensors = [
    "battery_level",
    "range",
    "pack_voltage",
    "charging_current",
    "charging_power",
    "charging_time_remaining",
    "charging_status",
    "charge_limit_ac",
    "charge_limit_dc",
    "ac_power_limit_pct",
    "ac_current_limit",
    "car_voltage",
    "car_voltage_filtered",
    "car_data_time",
    "low_voltage_shutdown_threshold",
  ]

  binary_sensors = [
    "connector_connected",
    "charging_inferred",
  ]

  buttons = [
    "wake_can_bus",
    "listen_can_bus",
  ]

  for sensor in sensors:
    publish_sensor_discovery(pm, sensor, device_info, config_prefix)

  for sensor in binary_sensors:
    publish_binary_sensor_discovery(pm, sensor, device_info, config_prefix)

  for button in buttons:
    publish_button_discovery(pm, button, device_info, config_prefix)

def status_thread():
  config_prefix = 'openpilot'
  status_prefix = ''

  #time.sleep(30)
  #f.write(str(datetime.datetime.now()) + '--------------------------------------------\n')
  #f.write("mqtt status daemon started\n\n")
  #f.flush()
  pm = messaging.PubMaster(['mqttPubQueue'])
  sm = messaging.SubMaster(['mqttRecvQueue'])
  logcan = messaging.sub_sock('can', timeout=10)
  dat = defaultdict(int)

  panda_state_timeout = int(1000 * 2.5 * DT_CTRL)  # 2.5x the expected pandaState frequency
  panda_state_sock = messaging.sub_sock('pandaState', timeout=panda_state_timeout)
  peripheral_state_sock = messaging.sub_sock('peripheralState')
  location_sock = messaging.sub_sock('gpsLocationExternal')
  device_sock = messaging.sub_sock('deviceState')

  publish_ha_discovery(pm, "FIRST", config_prefix)

  count = 0
  total_count = 0
  panda_prev = None
  location_prev = None
  device_prev = None
  soc_prev = None
  range_prev = None
  pack_voltage_prev = None
  charging_current_prev = None
  charging_power_prev = None
  charging_time_remaining_prev = None
  charging_status_prev = None
  sleeptimer = time.monotonic()
  params = Params()
  car_cache = CarStatusCache(params)
  battery_temp = BatteryTempTracker()  # min/max/trend for the onroad debug bar
  charge_12v = ChargeFrom12V()
  charge_listen = ChargeListen()
  charge_listen_prev = None
  last_probe = -CABLE_PROBE_INTERVAL_S  # first probe as soon as the conditions hold
  car_voltage_instant = None
  car_voltage_filtered = None
  car_voltage_last_t = None

  # The loop only drains non-blocking sockets, so without pacing it spins a core
  # at 100%. `can` is the fastest thing we read at 100Hz, so match that.
  rk = Ratekeeper(1 / DT_CTRL, print_delay_threshold=None)

  while True:
    cur_time = time.monotonic()

    # get can messages
    can_recv = messaging.drain_sock(logcan)
    bus = 1
    mqtt.getParsedMessages(can_recv, bus, dat, pm)
    car_cache.update(mqtt, can_recv, cur_time, datetime.datetime.now(datetime.UTC).timestamp())  # wall time: a data timestamp for HA
    battery_temp.update(can_recv, cur_time)

    # sample the 12V line every iteration so the low-pass advances at the real
    # peripheralState rate rather than the 30s publish cadence
    peripheral_msgs = [m for m in messaging.drain_sock(peripheral_state_sock)
                       if m.peripheralState.pandaType != log.PandaState.PandaType.unknown]
    if peripheral_msgs:
      car_voltage_instant = peripheral_msgs[-1].peripheralState.voltage / 1e3
      dt = cur_time - car_voltage_last_t if car_voltage_last_t is not None else 0.0
      if car_voltage_filtered is None or dt <= 0.0:
        car_voltage_filtered = car_voltage_instant
      else:
        alpha = dt / (CAR_VOLTAGE_LOW_PASS_TAU_S + dt)
        car_voltage_filtered += alpha * (car_voltage_instant - car_voltage_filtered)
      car_voltage_last_t = cur_time

    if cur_time > sleeptimer + 30: # update mqtt all 30s
      #f.write(str(datetime.datetime.now()) + " entering loop...\n")
      #f.flush()
      sleeptimer = cur_time

      # mqtt message receiver - subscribe to both command topics
      mqttd.subscribe(pm, "openpilot/command")
      mqttd.subscribe(pm, "openpilot/command/wake")
      mqttd.subscribe(pm, "openpilot/command/listen")
      sm.update(1)
      if count == 10:
        count = 0
        publish_ha_discovery(pm, total_count, config_prefix)
      count = count + 1

      if sm.updated["mqttRecvQueue"]:
        message = sm["mqttRecvQueue"]
        topic = message.topic if hasattr(message, 'topic') else ''
        payload = message.payload if hasattr(message, 'payload') else ''
        print(f"[MQTT] Received message on {topic}: {payload}")
        with open("/tmp/mqtt_wake.log", "a") as f:
          f.write(f"{datetime.datetime.now()} - Received: {topic} = {payload}\n")

        # receive-only CAN capture (CanListen in pandad.cc): payload = seconds, checked first because the wake
        # branch below also fires on any 'PRESS'
        if topic.endswith('/listen'):
          secs = listen_seconds(payload)
          print(f"[MQTT] CAN listen requested for {secs} s", flush=True)
          params.put("CanListenRequest", secs)
          last_probe = cur_time  # no cable probe (it transmits) right after
        # Handle wake CAN bus button press
        elif 'wake' in topic or payload == 'PRESS':
          print("[MQTT] Wake CAN bus button pressed - triggering wake", flush=True)
          with open("/tmp/mqtt_wake.log", "a") as f:
            f.write(f"{datetime.datetime.now()} - WAKE TRIGGERED\n")
          params.put_bool("CanWakeRequest", True)
          last_probe = cur_time

      panda = messaging.recv_sock(panda_state_sock)
      location = messaging.recv_sock(location_sock)
      device = messaging.recv_sock(device_sock)

      panda_prev = panda if panda else panda_prev
      device_prev = device if device else device_prev
      location_prev = location if location else location_prev

      onroad = device_prev is not None and device_prev.deviceState.started
      listen_on = charge_listen.update(cur_time, not onroad, car_cache.awake(cur_time), mqtt.connector_connected_out,
                                       car_voltage_filtered)
      if listen_on != charge_listen_prev:
        print(f"[MQTT] charge listen {'on' if listen_on else 'off'}", flush=True)
        params.put_bool("CanChargeListen", listen_on)
        charge_listen_prev = listen_on
      if should_probe_cable(params.get_bool("MqttConnected"), onroad, mqtt.connector_connected_out, car_voltage_filtered,
                            last_probe, cur_time, listen_on):
        print("[MQTT] cable state not known plugged in, requesting a CAN wake", flush=True)
        params.put_bool("CanWakeRequest", True)
        last_probe = cur_time

      topic = f"{status_prefix}/openpilot/status"
      content = {"panda_state": (strip_deprecated_keys(panda_prev.to_dict()) if panda_prev else None),
                }
      mqttd.publish(pm, topic, content)


      topic = f"openpilot/car_status"
      # asleep (no BMS frame for a minute) = not charging: a charging car keeps its buses awake. -1 here read as
      # -1 kW in HA's household-demand template once the cached SoC keeps the source on mqtt.
      awake = car_cache.awake(cur_time)
      charging_inferred = charge_12v.update(cur_time, not onroad, awake, car_voltage_filtered)
      time_remaining = mqtt.charging_time_remaining_out if awake else -1
      content = {"battery_level": car_cache.get(mqtt, "soc_out"),
                 "range": car_cache.get(mqtt, "range_out"),
                 "pack_voltage": mqtt.pack_voltage_out,
                 "charging_current": live_or(mqtt.charging_current_out, awake, 0.0),
                 "charging_power": live_or(mqtt.charging_power_out, awake, 0.0),
                 "charging_time_remaining_minutes": time_remaining,
                 "charging_time_remaining": format_time(time_remaining),
                 "charging_status": (mqtt.charging_status_out if awake and mqtt.charging_status_out != "unknown" else
                                     ("active" if charging_inferred else "idle")),
                 "charging_inferred": charging_inferred,
                 "charge_listen": listen_on,
                 "connector_connected": mqtt.connector_connected_out,
                 "charge_limit_ac": car_cache.get(mqtt, "charge_limit_ac_out"),
                 "charge_limit_dc": car_cache.get(mqtt, "charge_limit_dc_out"),
                 "ac_power_limit_pct": car_cache.get(mqtt, "ac_power_limit_pct_out"),
                 "ac_current_limit": car_cache.get(mqtt, "ac_current_limit_out"),
                 "car_data_time": car_cache.timestamp(),
                 "car_voltage": round(car_voltage_instant, 2) if car_voltage_instant is not None else None,
                 "car_voltage_filtered": round(car_voltage_filtered, 2) if car_voltage_filtered is not None else None,
                 "low_voltage_shutdown_threshold": VBATT_PAUSE_CHARGING,
                }
      mqttd.publish(pm, topic, content)

      soc_prev = mqtt.soc_out
      range_prev = mqtt.range_out
      pack_voltage_prev = mqtt.pack_voltage_out
      charging_current_prev = mqtt.charging_current_out
      charging_power_prev = mqtt.charging_power_out
      charging_time_remaining_prev = mqtt.charging_time_remaining_out
      charging_status_prev = mqtt.charging_status_out

    rk.keep_time()


def main():
  status_thread()

if __name__ == "__main__":
  main()