"""What the car sees, small enough for one UDP packet: the head unit's driving view, and the input of the overtaking advice.

Model frame at the car: x forward, y RIGHT positive, metres. Cars are [x, y, speed km/h, kind] with kind
0 = other, 1 = the one we follow, 2 = oncoming."""
import numpy as np

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.overtake_advice import Lead, Scene

XS = (0.0, 10.0, 20.0, 35.0, 50.0, 70.0, 100.0)
RADAR_TO_CAMERA = 1.52
RANGE = 200.0
ONCOMING_V = -5.0    # m/s over ground
MOVING_V = 5.0
MIN_SEEN_S = 0.4     # a track counts once it was there this long without a gap
MAX_CARS = 14
SERVICES = ["carState", "carControl", "modelV2", "radarState", "radarTracks", "longitudinalPlan", "longitudinalPlanSP"]


Line = tuple[np.ndarray, np.ndarray]


def _line(line) -> Line:
  """Read out of the message once: each access to a capnp list converts all of it."""
  return np.array(line.x), np.array(line.y)


def _at(line: Line, x: float) -> float:
  return float(np.interp(x, *line))


def _points(line: Line) -> list[float]:
  return [round(v, 1) for v in np.interp(XS, *line).tolist()]


class SceneBuilder:
  def __init__(self):
    self.seen: dict[int, float] = {}  # track id -> seconds

  def cars(self, sm, dt: float) -> list[tuple[float, float, float, int]]:
    """(x, y right-positive, speed over ground, track id) of every radar track seen for a while and moving."""
    points = sm["radarTracks"].points if sm.alive["radarTracks"] else []
    self.seen = {p.trackId: self.seen.get(p.trackId, -dt) + dt for p in points}
    v_ego = sm["carState"].vEgo
    return [(p.dRel + RADAR_TO_CAMERA, -p.yRel, p.vRel + v_ego, p.trackId) for p in points
            if self.seen[p.trackId] >= MIN_SEEN_S - 1e-6 and 0.0 < p.dRel < RANGE and abs(p.vRel + v_ego) > MOVING_V]

  @staticmethod
  def source(sm) -> str:
    """What holds the speed down: the model itself (lights, junctions, bends), a car ahead, or one of our limits."""
    first = str(sm["longitudinalPlan"].longitudinalPlanSource)
    if first == "e2e":
      return "model"
    return "lead" if first.startswith("lead") else str(sm["longitudinalPlanSP"].longitudinalPlanSource)

  def build(self, sm, dt: float = 0.1) -> tuple[Scene | None, dict]:
    cs, model = sm["carState"], sm["modelV2"]
    lines, probs = model.laneLines, [float(p) for p in model.laneLineProbs]
    ok = sm.alive["modelV2"] and sm.alive["carState"] and len(lines) == 4 and len(probs) == 4 and len(lines[0].x) > 1
    lead = sm["radarState"].leadOne
    engaged = bool(sm["carControl"].enabled and sm.alive["carControl"])
    v_set = float(cs.vCruiseCluster if cs.vCruiseCluster > 0 else cs.vCruise)
    v_set = v_set if 0 < v_set < 250 else 0.0
    out = {
      "ok": bool(ok), "kph": round(cs.vEgoCluster * CV.MS_TO_KPH if cs.vEgoCluster > 0 else cs.vEgo * CV.MS_TO_KPH, 1),
      "set": round(v_set), "en": engaged, "lat": bool(sm["carControl"].latActive),
      "bl": int(cs.leftBlinker) + 2 * int(cs.rightBlinker), "src": self.source(sm),
    }
    if not ok:
      return None, out

    ll = [_line(line) for line in lines]
    cars = self.cars(sm, dt)
    followed = next((c for c in cars if lead.radar and c[3] == lead.radarTrackId), None) if lead.present else None
    sides: dict[str, Lead | None] = {"left": None, "right": None}
    oncoming = False
    shown = []
    if lead.present and followed is None:  # seen by the camera only
      shown.append([round(lead.dRel + RADAR_TO_CAMERA, 1), round(-lead.yRel, 1), round(lead.vLead * CV.MS_TO_KPH), 1])
    ahead = Lead(float(lead.dRel), float(lead.vLead)) if lead.present else None
    for c in sorted(cars):
      x, y, v, _ = c
      coming = v < ONCOMING_V
      oncoming |= coming and probs[1] > 0.5 and 0.0 < _at(ll[1], x) - y < 4.0
      shown.append([round(x, 1), round(y, 1), round(v * CV.MS_TO_KPH), 1 if c is followed else 2 if coming else 0])
      if coming:
        continue
      if ahead is None and min(probs[1], probs[2]) > 0.5 and _at(ll[1], x) + 0.4 < y < _at(ll[2], x) - 0.4:
        ahead = Lead(x - RADAR_TO_CAMERA, v)  # too far away for the planner's lead
      for side, inner, outer, sign in (("left", 1, 0, -1.0), ("right", 2, 3, 1.0)):
        if probs[inner] < 0.5:
          continue
        off = sign * (y - _at(ll[inner], x))
        width = sign * (_at(ll[outer], x) - _at(ll[inner], x)) if probs[outer] > 0.4 else 3.5
        if 0.4 < off < min(max(width, 2.8), 4.5) + 0.3 and sides[side] is None:  # sorted: the nearest comes first
          sides[side] = Lead(x - RADAR_TO_CAMERA, v)

    out |= {
      "ll": [_points(line) for line in ll], "lp": [round(p, 1) for p in probs],
      "re": [_points(_line(line)) for line in model.roadEdges],
      "rs": [round(float(s), 1) for s in model.roadEdgeStds],
      "path": _points(_line(model.position)) if len(model.position.x) > 1 else [],
      "cars": shown[:MAX_CARS],
    }
    y0 = [_at(line, 0.0) for line in ll]
    scene = Scene(v_ego=float(cs.vEgo), v_set=v_set * CV.KPH_TO_MS, lead=ahead,
                  left=sides["left"], right=sides["right"], oncoming=oncoming, line_probs=(probs[0], probs[1], probs[2], probs[3]),
                  line_y=(y0[0], y0[1], y0[2], y0[3]), blinker=bool(cs.leftBlinker or cs.rightBlinker), engaged=engaged)
    return scene, out
