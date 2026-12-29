#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from dataclasses import dataclass
from typing import Any

import capnp
from openpilot.cereal import messaging, log, custom
from opendbc.car.structs import car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D
from openpilot.selfdrive.controls.lib.baic_radar_follow import BaicRadarFollow, MAX_RADAR_AGE_NS, lateral_at

from opendbc.car import structs
from opendbc.car.baic.radar_interface import MAX_SAMPLE_GAP_S
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed

RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame
BAIC_RADAR_MAX_AGE_NS = round(MAX_SAMPLE_GAP_S * 1e9)
BAIC_LEAD_HOLD_NS = 2 * BAIC_RADAR_MAX_AGE_NS


@dataclass
class BaicLeadMatch:
  track_id: int
  first_ns: int
  last_ns: int
  distance: float
  y: float


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.baic_object_edges = (0, 0)
    self.baic_accel_outlier_until = 0
    self.baic_range_samples: deque[tuple[int, float]] = deque(maxlen=12)
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float):
    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead

    # computed velocity and accelerations
    if self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def observe_baic_range(self, radar_ns: int) -> None:
    if self.baic_range_samples:
      age_ns = radar_ns - self.baic_range_samples[-1][0]
      if age_ns == 0:
        return
      if not 0 < age_ns <= BAIC_RADAR_MAX_AGE_NS:
        self.baic_range_samples.clear()
    self.baic_range_samples.append((radar_ns, self.dRel))

  def baic_range_is_nearly_steady(self) -> bool:
    if len(self.baic_range_samples) < 4:
      return False
    now_ns, distance = self.baic_range_samples[-1]
    history = [(now_ns - ns, d) for ns, d in self.baic_range_samples if 0 < now_ns - ns <= 300_000_000]
    # Independent range history must agree that the lead is not closing fast.
    return (len(history) >= 3 and history[0][0] >= 180_000_000 and
            all(abs(distance - d) <= 0.25 + 2.0 * age_ns * 1e-9 for age_ns, d in history))

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "present": True,
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def baic_distant_bearing_conflict(track, lead, v_ego, camera_range, model=None) -> bool:
  if track.dRel <= max(45., 2.5 * v_ego, -6. * track.vRel) or camera_range <= 0.:
    return False
  a, d = track.baic_object_edges
  if (not 0 < d < a <= 1023 or a - d > 160 or not math.isfinite(lead.y[0]) or
      not math.isfinite(lead.yStd[0]) or lead.yStd[0] < 0.):
    return False
  # Compare at the camera range in left-positive coordinates.
  tan_d = math.tan(math.radians((d - 512) / 16))
  tan_a = math.tan(math.radians((a - 512) / 16))
  alignment_slope = math.tan(math.radians(1.761))
  low = camera_range * tan_d
  high = camera_range * (tan_a + alignment_slope) + 0.092
  camera_y = -lead.y[0]
  margin = max(0.15, 2. * lead.yStd[0])
  if camera_y + margin < low or camera_y - margin > high:
    return True

  # A distant echo on a bend can match the range of a different camera lead.
  # Compare against the lane at the radar range, in model (right-positive) coordinates.
  if (model is None or len(model.velocity.x) == 0 or len(model.laneLines) != 4 or len(model.laneLineProbs) != 4
      or not (model.laneLineProbs[1] >= 0.6 and model.laneLineProbs[2] >= 0.6)
      or str(model.meta.laneChangeState) != "off"):
    return False
  x = track.dRel + RADAR_TO_CAMERA
  left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
  if not (2.4 <= right - left <= 4.5 and left <= lateral_at(model.position, x) <= right) or left <= 0. <= right:
    return False
  alignment = track.dRel * alignment_slope + 0.092
  if -track.dRel * tan_d < left or -track.dRel * tan_a - alignment > right:
    return True  # The full angular extent misses the lane under both calibrated alignments.
  center = -track.dRel * (tan_d + tan_a) * 0.5
  speed_delta = abs(lead.v[0] - model.velocity.x[0] - track.vRel)
  return (not left <= center - alignment <= center <= right and math.isfinite(speed_delta)
          and math.isfinite(lead.vStd[0]) and lead.vStd[0] > 0. and speed_delta > max(2., 2. * lead.vStd[0]))


def baic_distant_vision_agrees(track, v_ego, model) -> bool:
  if (model is None or not v_ego >= 70.0 / 3.6 or
      not track.dRel > max(55.0, 4.0 * -track.vRel)):
    return False
  return baic_steady_vision_agrees(model)


def baic_steady_vision_agrees(model) -> bool:
  if (model is None or not len(model.velocity.x) or not hasattr(model, "action") or
      model.action.shouldStop or not model.action.desiredAcceleration >= -0.2 or
      getattr(model.meta, "hardBrakePredicted", False) or str(model.meta.laneChangeState) != "off" or
      len(model.leadsV3) < 2):
    return False
  first, second = model.leadsV3[0], model.leadsV3[1]
  return (first.prob >= 0.65 and second.prob >= 0.65 and
          all(len(l.x) and len(l.y) and len(l.v) for l in (first, second)) and
          abs(first.x[0] - second.x[0]) <= 4.0 and abs(first.y[0] - second.y[0]) <= 0.6 and
          abs(first.v[0] - second.v[0]) <= 2.0)


def baic_distant_speed_conflict(track, lead, v_ego, model) -> bool:
  # Keep the confirmed camera lead when a distant radar return reports a
  # much lower speed. Radar keeps authority at short closing times.
  if not baic_distant_vision_agrees(track, v_ego, model):
    return False
  camera_relative_speed = lead.v[0] - model.velocity.x[0]
  if not (camera_relative_speed + v_ego > 12.0 and 0.0 < lead.vStd[0] <= 3.0):
    return False
  return camera_relative_speed - track.vRel > max(4.0, 2.5 * lead.vStd[0])


def baic_radar_filter_transient(track, v_ego, model) -> bool:
  if (not track.aLeadK < -2.5 or not v_ego >= 45.0 / 3.6 or
      not track.dRel >= max(40.0, 2.4 * v_ego) or not -1.0 <= track.vRel <= 2.0 or
      not baic_steady_vision_agrees(model) or not isinstance(track, Track) or not track.baic_range_is_nearly_steady()):
    return False
  # Keep both camera hypotheses and the measured radar range/speed. Only the
  # large projected deceleration disagrees with these independent observations.
  return all(lead.prob >= 0.85 and len(lead.a) != 0 and lead.a[0] >= -0.5 and
             lead.v[0] - model.velocity.x[0] >= -1.5 and
             abs(lead.v[0] - model.velocity.x[0] - track.vRel) <= 2.0
             for lead in (model.leadsV3[0], model.leadsV3[1]))


def limit_baic_radar_accel_outlier(track, lead, v_ego, model, fused):
  if baic_near_radar_filter_transient(track, v_ego, model):
    camera_relative_speed = min(hypothesis.v[0] - model.velocity.x[0] for hypothesis in (model.leadsV3[0], model.leadsV3[1]))
    # Distance, current radar speed, and both camera hypotheses show little
    # closing. Discard the transient in the velocity/acceleration projection.
    fused["vLeadK"] = min(track.vLead, v_ego + camera_relative_speed)
    fused["aLeadK"] = -1.0
    fused["baicProjectionLimited"] = True
    return
  if baic_radar_filter_transient(track, v_ego, model):
    fused["aLeadK"] = -2.5
  # A filter transient can persist after the measured range stops closing.
  # Keep measured range and speed and limit only its extrapolation.
  if not baic_distant_vision_agrees(track, v_ego, model):
    return
  camera_relative_speed = lead.v[0] - model.velocity.x[0]
  if not (track.vRel >= -1.0 and camera_relative_speed >= -1.5 and
          len(lead.a) and lead.a[0] >= -0.5 and
          abs(track.vRel - camera_relative_speed) <= 3.0):
    return
  if track.aLeadK < -10.0:
    track.baic_accel_outlier_until = track.cnt + round(1.25 / DT_MDL)
  if track.cnt < track.baic_accel_outlier_until and track.aLeadK < -1.5:
    fused["aLeadK"] = -1.5


def baic_near_radar_filter_transient(track, v_ego, model) -> bool:
  if (not isinstance(track, Track) or not track.aLeadK < -2.5 or not v_ego >= 45. / 3.6 or
      not max(18., 1.2 * v_ego) <= track.dRel < 40. or not -1. <= track.vRel <= 6. or
      not baic_steady_vision_agrees(model) or not track.baic_range_is_nearly_steady()):
    return False
  return all(lead.prob >= .85 and len(lead.a) and lead.a[0] >= -.5 and
             0. < lead.vStd[0] <= 2. and abs(lead.x[0] - RADAR_TO_CAMERA - track.dRel) <= 5. and
             -1.5 <= lead.v[0] - model.velocity.x[0] <= 3.
             for lead in (model.leadsV3[0], model.leadsV3[1]))


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track], *,
                          has_radar_lateral: bool = True, model=None):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA
  distance_limit = max(offset_vision_dist * .25, 5.)

  def sane(c):
    speed = c.vRel + v_ego
    return abs(c.dRel - offset_vision_dist) < distance_limit and (abs(speed - lead.v[0]) < 10 or speed > 3)

  if not has_radar_lateral:
    # BAIC supplies a placeholder, not a lateral measurement. Compare the
    # radar points in log space using distance and derived relative speed.
    dist_scale = max(lead.xStd[0], 1e-4)
    speed_scale = max(lead.vStd[0], 1e-4)

    track = min(tracks.values(),
                key=lambda c: abs(c.dRel - offset_vision_dist) / dist_scale + abs(c.vRel + v_ego - lead.v[0]) / speed_scale)
    # If the most likely echo is at an incompatible bearing, retain the vision
    # estimate. Selecting the runner-up can jump to another car on the same frame.
    if (sane(track) and not baic_distant_speed_conflict(track, lead, v_ego, model) and
        not baic_distant_bearing_conflict(track, lead, v_ego, offset_vision_dist, model)):
      return track
    return None

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  if sane(track):
    return track
  else:
    return None


def fuse_baic_lateral(track: Track, vision, v_ego: float) -> float:
  camera_y = float(-vision.y[0])
  edge_a, edge_d = track.baic_object_edges
  if not (8.0 <= track.dRel <= 16.0 and 0 < edge_d < edge_a <= 1023 and edge_a - edge_d <= 160 and vision.prob >= 0.85):
    return camera_y
  if not (abs(abs(camera_y) - 1.0) > 0.05 and 0.0 <= vision.yStd[0] <= 0.75 and
          abs(vision.x[0] - RADAR_TO_CAMERA - track.dRel) <= 1.5 and
          abs(vision.v[0] - (track.vRel + v_ego)) <= 2.5):
    return camera_y

  # The three parked positions support azimuth bounds but give different
  # optical zeros. Bracket the nominal and fitted camera alignment instead
  # of treating the A/D midpoint as a surveyed position in the vehicle frame.
  right = track.dRel * math.tan(math.radians((edge_d - 512) / 16))
  left = track.dRel * math.tan(math.radians((edge_a - 512) / 16))
  alignment = track.dRel * math.tan(math.radians(1.761)) + 0.092
  camera_uncertainty = max(0.15, vision.yStd[0])
  overlap_right = max(right, camera_y - camera_uncertainty)
  overlap_left = min(left + alignment, camera_y + camera_uncertainty)
  if not overlap_right < overlap_left:
    return camera_y

  fused = camera_y + 0.25 * ((overlap_left + overlap_right) * 0.5 - camera_y)
  # Keep the same lane classification used by BAIC brake and launch guards.
  return fused if (abs(fused) <= 1.0) == (abs(camera_y) <= 1.0) else camera_y


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float, lead_prob: float):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_ego + lead_v_rel_pred),
    "vLeadK": float(v_ego + lead_v_rel_pred),
    "aLeadK": float(lead_msg.a[0]),
    "aLeadTau": 0.3,
    "modelProb": float(lead_prob),
    "present": True,
    "radar": False,
    "radarTrackId": -1,
  }


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, lead_prob: float, CP: structs.CarParams, CP_SP: structs.CarParamsSP,
             low_speed_override: bool = True, *, model=None) -> dict[str, Any]:
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_prob > .5:
    track = match_vision_to_track(v_ego, lead_msg, tracks, has_radar_lateral=CP.brand != "baic", model=model)
  else:
    track = None

  lead_dict = {'present': False}
  if track is not None:
    lead_dict = track.get_RadarState(lead_prob)
    lead_dict = get_custom_yrel(CP, CP_SP, lead_dict, lead_msg)
    if CP.brand == "baic":
      limit_baic_radar_accel_outlier(track, lead_msg, v_ego, model, lead_dict)
  elif (track is None) and ready and (lead_prob > .5):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, lead_prob)

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['present']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


def get_custom_yrel(CP: structs.CarParams, CP_SP: structs.CarParamsSP, lead_dict: dict[str, Any],
                    lead_msg: capnp._DynamicStructReader) -> dict[str, Any]:
  # BAIC radar distance/velocity are validated, but its lateral position is not.
  # Only replace yRel after the normal radar-camera sanity match has succeeded;
  # this keeps radar-only low-speed braking disabled for an unconfirmed object.
  if CP.brand == "baic":
    lead_dict['yRel'] = float(-lead_msg.y[0])
  elif CP.brand == "hyundai" and (CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC or
                                  CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)):
    lead_dict['yRel'] = float(-lead_msg.y[0])

  return lead_dict


class RadarD:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParams, delay: float = 0.0):
    self.CP = CP
    self.CP_SP = CP_SP

    self.current_time = 0.0
    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)
    self.lead_prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL) for _ in range(2)]

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False
    self.baic_lead_match: BaicLeadMatch | None = None
    self.baic_radar_follow = BaicRadarFollow()

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    self.ready = sm.seen['modelV2']
    self.radar_state_valid = sm.all_checks()

    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      self.v_ego = sm['carState'].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']

    # BAIC radar errors or expired samples break radar continuity. Vision
    # still runs, and the original error bits remain visible to consumers.
    radar_error = any(getattr(rr.errors, flag, False) for flag in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"))
    radar_age = sm.logMonoTime['modelV2'] - sm.logMonoTime['radarTracks']
    if self.CP.brand == "baic" and (radar_error or abs(radar_age) > BAIC_RADAR_MAX_AGE_NS):
      self.tracks.clear()
    else:
      self._update_tracks(rr)
      if self.CP.brand == "baic":
        for track in self.tracks.values():
          if self.radar_state_valid:
            track.observe_baic_range(sm.logMonoTime["radarTracks"])
          else:
            track.baic_range_samples.clear()

    # *** publish radarState ***
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors

    if len(sm['modelV2'].velocity.x):
      model_v_ego = sm['modelV2'].velocity.x[0]
    else:
      model_v_ego = self.v_ego
    leads_v3 = sm['modelV2'].leadsV3
    if len(leads_v3) > 1:
      for i in range(2):
        # Asymmetric filter on lead prob to keep lead when uncertain
        lead_prob = leads_v3[i].prob
        if lead_prob > self.lead_prob_filters[i].x:
          self.lead_prob_filters[i].x = lead_prob
        else:
          self.lead_prob_filters[i].update(lead_prob)

      lead_one = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[0], model_v_ego, self.lead_prob_filters[0].x,
                          self.CP, self.CP_SP, low_speed_override=self.CP.brand != "baic", model=sm["modelV2"])
      if self.CP.brand == "baic":
        direct_track = self.tracks.get(lead_one.get("radarTrackId", -1))
        lead_one = self._keep_baic_lead(lead_one, leads_v3[0], sm.logMonoTime["modelV2"], sm.logMonoTime["radarTracks"],
                                            radar_error, sm["modelV2"])
        if direct_track is not None and self.radar_state_valid and not radar_error and abs(radar_age) <= 75_000_000:
          lead_one["yRel"] = fuse_baic_lateral(direct_track, leads_v3[0], self.v_ego)
      lead_two = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[1], model_v_ego, self.lead_prob_filters[1].x,
                                          self.CP, self.CP_SP, low_speed_override=False, model=sm["modelV2"])
      if self.CP.brand == "baic":
        model_ns = sm.logMonoTime["modelV2"]
        allows_fallback = (not lead_one["present"] and not lead_two["present"] and self.radar_state_valid and not radar_error
                           and abs(radar_age) <= MAX_RADAR_AGE_NS and sm.seen.get("carControl", False)
                           and sm.valid["carControl"] and abs(model_ns - sm.logMonoTime["carControl"]) <= MAX_RADAR_AGE_NS
                           and abs(model_ns - sm.logMonoTime["carState"]) <= MAX_RADAR_AGE_NS
                           and sm["carControl"].longActive and sm["carState"].canValid
                           and not sm["carState"].gasPressed and not sm["carState"].brakePressed)
        fallback = self.baic_radar_follow.update(sm["modelV2"], rr.points, self.v_ego, model_ns, enabled=allows_fallback)
        if fallback is not None:
          lead_one = fallback
      self.radar_state.leadOne = lead_one
      self.radar_state.leadTwo = lead_two

    else:
      self.baic_lead_match = None
      self.baic_radar_follow.history.clear()

  def _keep_baic_lead(self, lead, vision, model_ns, radar_ns, can_error, model=None):
    match = self.baic_lead_match
    # A single, fresh track and a still-present camera lead are required.
    # This does not enable BAIC's radar-only override.
    if (can_error or not self.radar_state_valid or len(self.tracks) != 1 or
        abs(model_ns - radar_ns) > BAIC_RADAR_MAX_AGE_NS or self.v_ego < V_EGO_STATIONARY):
      self.baic_lead_match = None
      return lead

    track = next(iter(self.tracks.values()))
    if lead.get("radar") and lead["radarTrackId"] == track.identifier:
      first_ns = model_ns
      if match is not None and match.track_id == track.identifier and 0 < model_ns - match.last_ns <= 3 * DT_MDL * 1e9:
        first_ns = match.first_ns
      self.baic_lead_match = BaicLeadMatch(track.identifier, first_ns, model_ns, track.dRel, lead["yRel"])
      return lead

    if (lead.get("radar") is not False or match is None or match.track_id != track.identifier or
        match.last_ns - match.first_ns < BAIC_RADAR_MAX_AGE_NS or
        not 0 < model_ns - match.last_ns <= BAIC_LEAD_HOLD_NS):
      self.baic_lead_match = None
      return lead

    # Only bridge a larger camera range estimate for a closing track. Keep
    # camera-only when the estimate is closer or moves sideways.
    age = (model_ns - match.last_ns) * 1e-9
    error_x = lead["dRel"] - track.dRel
    if (not track.vRel < 0.0 or abs(track.dRel - match.distance - age * track.vRel) > 1.0 or
        not abs(lead["yRel"]) < 1.0 or not abs(lead["yRel"] - match.y) <= 0.6 or error_x <= 0):
      self.baic_lead_match = None
      return lead

    # Abstain when this frame gives insufficient support. Only a fresh
    # ordinary radar-camera match may extend the original hold deadline.
    if (not vision.prob > 0.5 or not max(5.0, lead["dRel"] * 0.25) < error_x <= 2.0 * vision.xStd[0] or
        not abs(track.vRel + self.v_ego - vision.v[0]) <= 3.0):
      return lead

    if (baic_distant_speed_conflict(track, vision, self.v_ego, model) or
        baic_distant_bearing_conflict(track, vision, self.v_ego, lead["dRel"], model)):
      self.baic_lead_match = None
      return lead
    fused = track.get_RadarState(min(lead["modelProb"], vision.prob))
    fused["yRel"] = lead["yRel"]
    limit_baic_radar_accel_outlier(track, vision, self.v_ego, model, fused)
    return fused


  def _update_tracks(self, rr: car.RadarData):
    if self.CP.brand == "baic":
      edges = {point.trackId: (getattr(point, "baicObjectEdgeA", 0), getattr(point, "baicObjectEdgeD", 0))
               for point in rr.points}
    else:
      edges = {}
    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel] for pt in rr.points}

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead)
      self.tracks[ids].baic_object_edges = edges.get(ids, (0, 0))

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(6, Priority.CTRL_LOW)

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  cloudlog.info("radard is waiting for CarParamsSP")
  CP_SP = messaging.log_from_bytes(Params().get("CarParamsSP", block=True), custom.CarParamsSP)
  cloudlog.info("radard got CarParamsSP")

  # *** setup messaging
  follow_topics = ['carControl'] if CP.brand == "baic" else []
  sm = messaging.SubMaster(['modelV2', 'carState', 'radarTracks', *follow_topics], poll='modelV2',
                           ignore_alive=follow_topics, ignore_avg_freq=follow_topics, ignore_valid=follow_topics)
  pm = messaging.PubMaster(['radarState'])

  RD = RadarD(CP, CP_SP, CP.radarDelay)

  while 1:
    sm.update()

    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)


if __name__ == "__main__":
  main()
