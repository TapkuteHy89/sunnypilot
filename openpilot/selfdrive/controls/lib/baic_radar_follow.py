"""BAIC moving radar targets supported by lane geometry when vision has no lead."""

from bisect import bisect_right
from dataclasses import dataclass
import math

RADAR_TO_CAMERA_M = 1.52
MAX_RADAR_AGE_NS = 75_000_000
MIN_ACQUISITION_NS = 300_000_000
MAX_HOLD_NS = 300_000_000
EXPOSED_TRACK_HOLD_NS = 650_000_000
MAX_MODEL_GAP_NS = 90_000_000
HANDOFF_RELEASE_JERK = 0.5  # m/s³, positive requests only
LEAD_TRANSITION_CLEAR_NS = 1_000_000_000


def lateral_at(line, distance):
  x, y = line.x, line.y
  if len(x) < 2 or len(x) != len(y) or not x[0] <= distance <= x[-1]:
    return math.nan
  index = bisect_right(x, distance)
  if index == len(x):
    return float(y[-1])
  span = x[index] - x[index - 1]
  if not span > 0.0:
    return math.nan
  return y[index - 1] + (distance - x[index - 1]) / span * (y[index] - y[index - 1])


@dataclass(frozen=True)
class RadarObservation:
  track_id: int
  distance: float
  relative_speed: float
  lateral: float
  both_centers_inside: bool
  bounds_overlap: bool


def radar_lateral_bounds(point):
  a, d = getattr(point, "baicObjectEdgeA", 0), getattr(point, "baicObjectEdgeD", 0)
  if not 0 < d < a <= 1023 or a - d > 160:
    return None
  distance = float(point.dRel)
  low, high = (-distance * math.tan(math.radians((edge - 512) / 16)) for edge in (a, d))
  alignment = distance * math.tan(math.radians(1.761)) + 0.092
  return low, high, alignment


def observe(point, model, v_ego):
  distance, speed = float(point.dRel), float(point.vRel)
  if not (5.0 <= distance <= 45.0 and speed < -1.75 and 0.0 < v_ego + speed <= 8.4):
    return None
  bounds = radar_lateral_bounds(point)
  if bounds is None:
    return None

  x = distance + RADAR_TO_CAMERA_M
  left, right = (lateral_at(model.laneLines[index], x) for index in (1, 2))
  path = lateral_at(model.position, x)
  if not (2.4 <= right - left <= 4.5 and left <= path <= right):
    return None
  low, high, alignment = bounds
  center = (low + high) * 0.5
  both_centers_inside = left <= center - alignment <= center <= right
  bounds_overlap = max(left, low - alignment) <= min(right, high)
  return RadarObservation(int(point.trackId), distance, speed, -center, both_centers_inside, bounds_overlap)


@dataclass(frozen=True)
class RadarHistory:
  stamp: int
  distance: float
  first_agreement: int | None
  last_confirmation: int | None


def radar_lane_confirmed(lane_probs):
  left, right = (lane_probs[i] for i in (1, 2))
  return left >= 0.55 and right >= 0.55 and max(left, right) >= 0.65


def baic_closing_radar_overlaps_path(model, points, v_ego):
  return len(model.laneLines) == 4 and any(
    (observation := observe(point, model, v_ego)) is not None and observation.bounds_overlap for point in points
  )


def baic_uncertain_radar_approach(model, points, v_ego):
  """Detect a closing echo that may overlap the path when one lane edge is weak."""
  if (len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or
      not max(model.laneLineProbs[1], model.laneLineProbs[2]) >= 0.6 or radar_lane_confirmed(model.laneLineProbs)):
    return False
  return baic_closing_radar_overlaps_path(model, points, v_ego)


def closing_echo_during_transition(model, points, *, min_closing_speed=1.75):
  """An approaching echo can veto acceleration while its lane is uncertain."""
  lanes_valid = len(model.laneLines) == 4 and len(model.laneLineProbs) == 4 and radar_lane_confirmed(model.laneLineProbs)
  for point in points:
    distance, speed = float(point.dRel), float(point.vRel)
    if not (1.0 < distance <= 45.0 and speed < -min_closing_speed):
      continue
    if not lanes_valid:
      return True

    bounds = radar_lateral_bounds(point)
    if bounds is None:
      return True
    x = distance + RADAR_TO_CAMERA_M
    left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
    path = lateral_at(model.position, x)
    if not (2.4 <= right - left <= 4.5 and left <= path <= right):
      return True
    low, high, alignment = bounds
    if max(left, low - alignment) <= min(right, high):
      return True
  return False


def nearer_path_echo(lead, points, model, v_ego, exposed_id=None):
  """Find one nearer object close to the predicted path under both radar alignments."""
  if (not 5.0 < v_ego or len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or
      not max(model.laneLineProbs[1], model.laneLineProbs[2]) >= 0.6):
    return None
  candidate = None
  for point in points:
    # Start with a closing measurement. The same object can briefly coast at
    # the ego speed while the camera is still resolving the cut-out.
    max_speed = 0.25 if point.trackId == exposed_id else -0.5
    if not (point.trackId >= 0 and 5.0 <= point.dRel <= 45.0 and -v_ego < point.vRel <= max_speed and
            lead.dRel - point.dRel >= max(5., lead.dRel * .25)):
      continue
    bounds = radar_lateral_bounds(point)
    if bounds is None:
      continue
    x = point.dRel + RADAR_TO_CAMERA_M
    left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
    path = lateral_at(model.position, x)
    low, high, alignment = bounds
    center = (low + high) * 0.5
    if (2.4 <= right - left <= 4.5 and left <= path <= right and
        max(abs(center - path), abs(center - alignment - path)) <= 1.0):
      if candidate is not None:
        return None
      candidate = point
  return candidate


class BaicRadarHandoff:
  """Veto positive acceleration briefly when the camera switches to a farther range."""
  def __init__(self):
    self.track_id = None
    self.last_stamp = None
    self.last_match = None
    self.distance = 0.0
    self.holding = False
    self.exposed = False
    self.release_limit = None
    self.last_scan = None

  def limit_accel(self, target, dt, *, active):
    """Resume acceleration gradually. Pass every braking request through immediately."""
    if not active or (target < 0.0 and not self.holding):
      self.release_limit = None
    elif self.holding:
      self.release_limit = 0.0
    elif self.release_limit is not None and target > 0.0:
      self.release_limit += HANDOFF_RELEASE_JERK * dt
      if target <= self.release_limit:
        self.release_limit = None
    return target if self.release_limit is None else min(target, self.release_limit)

  def update(self, stamp, lead, secondary, points, model, v_ego=0.0, *, scan_stamp=None):
    previous_stamp = self.last_stamp
    previous_id = self.track_id
    previous_scan = self.last_scan
    was_holding = self.holding
    self.last_scan = scan_stamp
    self.last_stamp = stamp
    self.holding = False
    if lead is None or not lead.present or not 0.0 < lead.dRel < math.inf or stamp <= 0:
      self.track_id = None
      self.exposed = False
      self.last_match = None
      return False

    # Only a fresh primary fusion can start or extend the handoff window.
    if lead.radar:
      self.exposed = False
      corroborated = secondary.present and secondary.radar and secondary.radarTrackId == lead.radarTrackId
      self.track_id = lead.radarTrackId if lead.radarTrackId >= 0 and (lead.modelProb >= 0.9 or corroborated) else None
      self.last_match = stamp
      self.distance = lead.dRel
      return False

    if (self.last_match is None or previous_stamp is None or not 0 < stamp - previous_stamp <= MAX_MODEL_GAP_NS or
        not 0 < stamp - self.last_match <= EXPOSED_TRACK_HOLD_NS):
      self.track_id = None
      self.exposed = False
      self.last_match = None
      return False

    # The departing camera hypothesis can persist while a new radar scan
    # reveals a nearer vehicle. Use that echo only to limit acceleration.
    if (scan_stamp is not None and abs(lead.yRel) > 1.8 and
        (not secondary.present or (not secondary.radar and abs(secondary.yRel) > 1.8))):
      echo = nearer_path_echo(lead, points, model, v_ego, previous_id if self.exposed else None)
      fresh_scan = previous_scan is None or scan_stamp > previous_scan
      if self.exposed:
        if (echo is not None and echo.trackId == previous_id and abs(echo.dRel - self.distance) <= 1.0 and
            (previous_scan is None or scan_stamp >= previous_scan)):
          self.distance = echo.dRel
          self.holding = was_holding or fresh_scan
          return self.holding
        self.last_match = None
      elif echo is not None and fresh_scan and stamp - self.last_match <= MAX_HOLD_NS:
        self.track_id = echo.trackId
        self.distance = echo.dRel
        self.exposed = True
        return False

    if self.exposed or previous_id is None or stamp - self.last_match > MAX_HOLD_NS:
      self.track_id = None
      self.exposed = False
      return False

    # Reject a reused ID or a discontinuity in the measured range.
    elapsed = stamp - previous_stamp
    point = next((p for p in points if p.trackId == self.track_id), None)
    if (point is None or not 1.0 < point.dRel <= 45.0 or not math.isfinite(point.vRel) or
        abs(point.dRel - self.distance - point.vRel * elapsed * 1e-9) > 1.0):
      self.track_id = None
      return False
    self.distance = point.dRel
    self.holding = (lead.dRel - point.dRel >= max(5.0, lead.dRel * 0.25) and
                    closing_echo_during_transition(model, (point,), min_closing_speed=0.0))
    if not self.holding:
      self.track_id = None
    return self.holding


class BaicLeadTransition:
  """Delay positive acceleration until the scene is confirmed after lead loss."""
  def __init__(self):
    self.had_lead = False
    self.pending = False
    self.clear_since = None
    self.last_stamp = None

  def update(self, *, active, stamp, lead_fresh, has_lead, tracks_fresh, closing_echo):
    if not active:
      self.had_lead = False
      self.pending = False
      self.clear_since = None
      self.last_stamp = None
      return False

    if self.had_lead and (not lead_fresh or not has_lead):
      self.pending = True
    if lead_fresh:
      self.had_lead = has_lead

    consecutive = self.last_stamp is not None and 0 < stamp - self.last_stamp <= MAX_MODEL_GAP_NS
    self.last_stamp = stamp
    if not self.pending:
      return False

    if not (lead_fresh and tracks_fresh) or closing_echo:
      self.clear_since = None
    elif self.clear_since is None or not consecutive:
      self.clear_since = stamp
    elif stamp - self.clear_since >= LEAD_TRANSITION_CLEAR_NS:
      self.pending = False
      self.clear_since = None
    return self.pending


class BaicRadarFollow:
  def __init__(self):
    self.history: dict[int, RadarHistory] = {}

  def update(self, model, points, v_ego, stamp, *, enabled):
    if (not enabled or len(model.laneLines) != 4 or len(model.laneLineProbs) != 4
        or not max(model.laneLineProbs[1], model.laneLineProbs[2]) >= 0.6):
      self.history.clear()
      return None

    lane_confirmed = radar_lane_confirmed(model.laneLineProbs)
    next_history = {}
    candidates = []
    for point in points:
      observation = observe(point, model, v_ego)
      if observation is None or not observation.bounds_overlap:
        continue
      previous = self.history.get(observation.track_id)
      if previous is not None and not 0 < stamp - previous.stamp <= MAX_MODEL_GAP_NS:
        previous = None
      first_agreement = None
      last_confirmation = None
      # A single visible boundary cannot establish that a radar-only object is
      # in the lane. Previously confirmed tracks retain only the existing hold.
      if lane_confirmed and observation.both_centers_inside:
        first_agreement = previous.first_agreement if previous is not None else None
        if first_agreement is None:
          first_agreement = stamp
        if stamp - first_agreement >= MIN_ACQUISITION_NS:
          last_confirmation = stamp
      if (last_confirmation is None and previous is not None
          and previous.last_confirmation is not None and stamp - previous.last_confirmation <= MAX_HOLD_NS
          and observation.distance <= previous.distance + 0.25):
        last_confirmation = previous.last_confirmation
      next_history[observation.track_id] = RadarHistory(stamp, observation.distance, first_agreement, last_confirmation)
      if last_confirmation is not None:
        candidates.append(observation)

    self.history = next_history
    if len(candidates) != 1:
      return None

    observation = candidates[0]
    speed = v_ego + observation.relative_speed
    # Use the measured speed and keep camera-only stop and launch guards gated by modelProb.
    return {"dRel": observation.distance, "yRel": observation.lateral, "vRel": observation.relative_speed,
            "vLead": speed, "vLeadK": speed, "aLeadK": 0.0, "aLeadTau": 1.5,
            "present": True, "modelProb": 0.0, "radar": True, "radarTrackId": observation.track_id}
