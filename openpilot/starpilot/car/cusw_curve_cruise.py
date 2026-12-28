"""Curve-speed and lead-approach ACC button control for JEEP_CHEROKEE_5TH_GEN.

Only runs for the 5th-gen Jeep Cherokee CUSW platform when ``CurveSpeedController``
is enabled. Pulses stock ACC cruise buttons (0x2FA via ``CS.redneck_send_button``)
to slow for upcoming model or OSM map curves, or slower/stopped lead cars (down
to 30 km/h / 20 mph for lead approach, letting stock Jeep ACC radar take over)
and restore back to the driver's set speed. No speed-limit-controller adjustments
are performed here.
"""

from __future__ import annotations

import math

from openpilot.starpilot.curve_speed.learning import LearnedCurve
from openpilot.starpilot.curve_speed.target import (
  CurveProfile,
  MAX_STEP_SECONDS,
  MIN_SPEED,
  TargetFilter,
  evaluate,
)

CUSW_FINGERPRINT = "JEEP_CHEROKEE_5TH_GEN"
CURVE_SPEED_PARAM = "CurveSpeedController"

SEND_BUTTON_NONE = 0
SEND_BUTTON_INCREASE = 1
SEND_BUTTON_DECREASE = 2

DT_CTRL = 0.01
DT_MDL = 0.05
KPH_TO_MS = 1.0 / 3.6
MS_TO_KPH = 3.6
MPH_TO_KPH = 1.609344
MS_TO_MPH = MS_TO_KPH / MPH_TO_KPH

# Proven button pulse timing from legacy selfdrive/car/redneck_cruise.py
INCREASE_INACTIVE_TIMER = 0.12
DECREASE_INACTIVE_TIMER = 0.05
MANUAL_BUTTON_INACTIVE_TIMER = 0.6
MANUAL_BUTTON_INACTIVE_NS = int(MANUAL_BUTTON_INACTIVE_TIMER * 1e9)
MANUAL_BUTTON_HOLD_MAX_NS = 5_000_000_000

MODEL_MAX_AGE_NS = 500_000_000
RADAR_MAX_AGE_NS = 500_000_000
MAPD_MAX_AGE_NS = 2_000_000_000
LEAD_MAX_DIST_M = 120.0
LEAD_MIN_V_LEAD_MS = -1.0
LEAD_MODEL_PROB_MIN = 0.75
LEAD_CONFIRM_S = 0.25
LEAD_CONFIRM_NS = int(LEAD_CONFIRM_S * 1e9)
LEAD_CLOSING_MARGIN_MS = 0.5
LEAD_COMFORT_DECEL_MS2 = 1.1
LEAD_MIN_SPEED_KPH = 30.0
LEAD_MIN_SPEED_MPH = 20.0
LEAD_MIN_SPEED_MS = LEAD_MIN_SPEED_KPH * KPH_TO_MS
LEAD_RELEASE_HOLD_S = 1.5
LEAD_RELEASE_HOLD_NS = int(LEAD_RELEASE_HOLD_S * 1e9)
HYSTERESIS_KPH = 1.5
HYSTERESIS_MS = HYSTERESIS_KPH * KPH_TO_MS
DECREASE_HYSTERESIS_KPH = 1.0
DECREASE_HYSTERESIS_MS = DECREASE_HYSTERESIS_KPH * KPH_TO_MS
CURVE_RELEASE_HOLD_S = 1.0
CURVE_RELEASE_HOLD_NS = int(CURVE_RELEASE_HOLD_S * 1e9)
RESTORE_TOLERANCE_MS = 0.1

SPEED_BUTTONS = frozenset({"accelCruise", "decelCruise", "setCruise"})
PAUSE_BUTTONS = frozenset({"accelCruise", "decelCruise", "setCruise", "resumeCruise", "cancel", "mainCruise"})
_MAPD_MATCHED_STATUSES = frozenset({"matchedNoLimit", "matchedLimit"})

# Matches opendbc/car/car.capnp CarState.ButtonEvent.Type without importing capnp
_BUTTON_RAW_TO_NAME = {
  3: "accelCruise",
  4: "decelCruise",
  5: "cancel",
  8: "mainCruise",
  9: "setCruise",
  10: "resumeCruise",
  11: "gapAdjustCruise",
}

# Matches cereal/custom.capnp MapdOut.SampleStatus without importing capnp
_MAPD_STATUS_RAW_TO_NAME = {
  4: "matchedNoLimit",
  5: "matchedLimit",
}


def _finite_positive(value: object) -> float:
  if isinstance(value, bool):
    return 0.0
  try:
    result = float(value)
  except (TypeError, ValueError, OverflowError):
    return 0.0
  return result if math.isfinite(result) and result > 0.0 else 0.0


def _cluster_speed_ms(cs) -> float:
  cruise = getattr(cs, "cruiseState", None)
  if cruise is None:
    return 0.0
  speed = _finite_positive(getattr(cruise, "speedCluster", 0.0))
  if speed > 0.0:
    return speed
  return _finite_positive(getattr(cruise, "speed", 0.0))


def _button_name(event_type: object) -> str | None:
  if isinstance(event_type, str):
    return event_type
  if hasattr(event_type, "raw"):
    try:
      return _BUTTON_RAW_TO_NAME.get(int(event_type.raw))
    except (TypeError, ValueError):
      return None
  if isinstance(event_type, int) and not isinstance(event_type, bool):
    return _BUTTON_RAW_TO_NAME.get(event_type)
  name = getattr(event_type, "name", None)
  return name if isinstance(name, str) else None


def _mapd_status_name(status: object) -> str | None:
  if isinstance(status, str):
    return status
  if hasattr(status, "raw"):
    try:
      return _MAPD_STATUS_RAW_TO_NAME.get(int(status.raw))
    except (TypeError, ValueError):
      return None
  if isinstance(status, int) and not isinstance(status, bool):
    return _MAPD_STATUS_RAW_TO_NAME.get(status)
  name = getattr(status, "name", None)
  return name if isinstance(name, str) else None


def _confident_lead(lead) -> tuple[float, float] | None:
  if lead is None or not bool(getattr(lead, "present", False)):
    return None
  try:
    d_rel = float(getattr(lead, "dRel", math.nan))
    v_lead = float(getattr(lead, "vLead", math.nan))
    radar_matched = bool(getattr(lead, "radar", False))
    model_prob = float(getattr(lead, "modelProb", 0.0))
  except (TypeError, ValueError, OverflowError):
    return None
  if not (math.isfinite(d_rel) and 0.0 < d_rel <= LEAD_MAX_DIST_M):
    return None
  if not (math.isfinite(v_lead) and v_lead >= LEAD_MIN_V_LEAD_MS):
    return None
  if not radar_matched and not (math.isfinite(model_prob) and model_prob >= LEAD_MODEL_PROB_MIN):
    return None
  return d_rel, max(0.0, v_lead)


def is_supported(cp) -> bool:
  return str(getattr(cp, "carFingerprint", "")) == CUSW_FINGERPRINT


class CuswCurveCruise:
  """Stateful curve-speed cruise button controller for JEEP_CHEROKEE_5TH_GEN."""

  def __init__(self, *, enabled: bool = False, comfort: LearnedCurve | None = None) -> None:
    self._enabled = bool(enabled)
    self._comfort = comfort if comfort is not None else LearnedCurve()
    self._target_filter = TargetFilter()

    self.driver_set_speed_ms: float | None = None
    self._was_engaged = False
    self._modified_set_speed = False
    self._manual_speed_sync = False
    self._held_buttons: dict[str, int] = {}
    self._manual_cooldown_until_ns = 0
    self._last_now_ns = 0

    self._last_model_ns = 0
    self._target_ms: float | None = None
    self._lead_confirm_start_ns = 0
    self._release_hold_until_ns = 0

    self.state = "inactive"
    self._pre_active_dir = ""
    self.pre_active_timer = 0
    self.is_ready = False
    self.is_ready_prev = False

  @property
  def enabled(self) -> bool:
    return self._enabled

  def set_enabled(self, enabled: bool) -> None:
    self._enabled = bool(enabled)

  def _reset_curve_and_pulse(self) -> None:
    self._target_filter.reset()
    self._last_model_ns = 0
    self._target_ms = None
    self._lead_confirm_start_ns = 0
    self._release_hold_until_ns = 0
    self.state = "inactive"
    self._pre_active_dir = ""
    self.pre_active_timer = 0
    self.is_ready = False
    self.is_ready_prev = False

  def reset(self) -> None:
    self.driver_set_speed_ms = None
    self._was_engaged = False
    self._modified_set_speed = False
    self._manual_speed_sync = False
    self._held_buttons.clear()
    self._manual_cooldown_until_ns = 0
    self._last_now_ns = 0
    self._reset_curve_and_pulse()

  def _process_manual_buttons(self, cs, now_ns: int, cluster_ms: float) -> bool:
    for event in getattr(cs, "buttonEvents", ()) or ():
      name = _button_name(getattr(event, "type", None))
      if name not in PAUSE_BUTTONS:
        continue
      pressed = bool(getattr(event, "pressed", False))
      if pressed:
        self._held_buttons[name] = now_ns
      else:
        self._held_buttons.pop(name, None)
      self._manual_cooldown_until_ns = max(self._manual_cooldown_until_ns, now_ns + MANUAL_BUTTON_INACTIVE_NS)
      if name in SPEED_BUTTONS:
        self._manual_speed_sync = True
        self._modified_set_speed = False
        if cluster_ms > 0.0:
          self._driver_set_speed_ms_set(cluster_ms)

    # Guard against a missed release edge so a single dropped CAN packet cannot latch forever.
    expired = [btn for btn, press_ns in self._held_buttons.items() if now_ns - press_ns > MANUAL_BUTTON_HOLD_MAX_NS]
    for btn in expired:
      self._held_buttons.pop(btn, None)

    return bool(self._held_buttons) or now_ns < self._manual_cooldown_until_ns

  def _driver_set_speed_ms_set(self, speed_ms: float) -> None:
    if speed_ms > 0.0:
      self.driver_set_speed_ms = speed_ms

  def _update_curve_target(self, cs, sm, now_ns: int, driver_set_ms: float) -> float:
    floor_ms = min(MIN_SPEED, driver_set_ms)
    try:
      seen = bool(sm.seen.get("modelV2", False))
      valid = bool(sm.valid.get("modelV2", False))
      model_ns = int(sm.logMonoTime.get("modelV2", 0) or 0)
    except (AttributeError, KeyError, TypeError, ValueError):
      seen, valid, model_ns = False, False, 0

    if not (seen and valid and 0 < model_ns <= now_ns and now_ns - model_ns <= MODEL_MAX_AGE_NS):
      self._target_filter.reset()
      self._last_model_ns = 0
      self._target_ms = driver_set_ms
      return driver_set_ms

    if model_ns != self._last_model_ns:
      try:
        model = sm["modelV2"]
      except (AttributeError, KeyError, TypeError):
        model = None
      profile = CurveProfile.from_model(model, model_ns) if model is not None else None
      if profile is None:
        self._target_filter.reset()
        self._last_model_ns = 0
        self._target_ms = driver_set_ms
        return driver_set_ms

      if self._last_model_ns <= 0 or model_ns < self._last_model_ns:
        self._target_filter.reset()
        dt_s = DT_MDL
      else:
        raw_dt = (model_ns - self._last_model_ns) * 1e-9
        if raw_dt <= 0.0 or raw_dt > MAX_STEP_SECONDS:
          self._target_filter.reset()
          dt_s = DT_MDL
        else:
          dt_s = raw_dt

      ego_raw = getattr(cs, "vEgo", 0.0)
      try:
        ego_ms = float(ego_raw)
        if not math.isfinite(ego_ms) or ego_ms < 0.0:
          ego_ms = driver_set_ms
      except (TypeError, ValueError, OverflowError):
        ego_ms = driver_set_ms

      try:
        envelope = evaluate(profile, self._comfort, driver_set_ms)
        filtered = self._target_filter.step(envelope, ego_mps=ego_ms, cruise_mps=driver_set_ms, dt=dt_s)
      except (ValueError, OverflowError):
        self._target_filter.reset()
        self._last_model_ns = 0
        self._target_ms = driver_set_ms
        return driver_set_ms

      self._last_model_ns = model_ns
      self._target_ms = min(driver_set_ms, max(floor_ms, filtered))
      return self._target_ms

    cached = self._target_ms if self._target_ms is not None else driver_set_ms
    self._target_ms = min(driver_set_ms, max(floor_ms, cached))
    return self._target_ms

  def _update_map_curve_target(self, sm, now_ns: int, driver_set_ms: float) -> float:
    floor_ms = min(MIN_SPEED, driver_set_ms)
    try:
      seen = bool(sm.seen.get("mapdOut", False))
      valid = bool(sm.valid.get("mapdOut", False))
      mapd_ns = int(sm.logMonoTime.get("mapdOut", 0) or 0)
    except (AttributeError, KeyError, TypeError, ValueError):
      return driver_set_ms

    if not (seen and valid and 0 < mapd_ns <= now_ns and now_ns - mapd_ns <= MAPD_MAX_AGE_NS):
      return driver_set_ms

    try:
      mapd = sm["mapdOut"]
    except (AttributeError, KeyError, TypeError):
      return driver_set_ms
    if mapd is None or not bool(getattr(mapd, "tileLoaded", False)):
      return driver_set_ms
    if _mapd_status_name(getattr(mapd, "roadStatus", None)) not in _MAPD_MATCHED_STATUSES:
      return driver_set_ms

    map_curve_ms = _finite_positive(getattr(mapd, "mapCurveSpeed", 0.0))
    if map_curve_ms <= 0.0:
      return driver_set_ms
    return min(driver_set_ms, max(floor_ms, map_curve_ms))

  @staticmethod
  def _lead_floor_ms(driver_set_ms: float, is_metric: bool) -> float:
    min_ms = LEAD_MIN_SPEED_MS if is_metric else LEAD_MIN_SPEED_MPH * MPH_TO_KPH * KPH_TO_MS
    return min(min_ms, driver_set_ms)

  def _update_lead_target(self, sm, now_ns: int, driver_set_ms: float, *, is_metric: bool) -> float:
    try:
      seen = bool(sm.seen.get("radarState", False))
      valid = bool(sm.valid.get("radarState", False))
      radar_ns = int(sm.logMonoTime.get("radarState", 0) or 0)
    except (AttributeError, KeyError, TypeError, ValueError):
      seen, valid, radar_ns = False, False, 0

    if not (seen and valid and 0 < radar_ns <= now_ns and now_ns - radar_ns <= RADAR_MAX_AGE_NS):
      self._lead_confirm_start_ns = 0
      return driver_set_ms

    try:
      radar_state = sm["radarState"]
      lead = getattr(radar_state, "leadOne", None)
    except (AttributeError, KeyError, TypeError):
      lead = None

    sample = _confident_lead(lead)
    if sample is None:
      self._lead_confirm_start_ns = 0
      return driver_set_ms

    if self._lead_confirm_start_ns <= 0 or now_ns < self._lead_confirm_start_ns:
      self._lead_confirm_start_ns = now_ns
    if now_ns - self._lead_confirm_start_ns < LEAD_CONFIRM_NS:
      return driver_set_ms

    d_rel, v_lead = sample
    if v_lead >= driver_set_ms - LEAD_CLOSING_MARGIN_MS:
      return driver_set_ms

    d_buffer = max(15.0, 1.5 * v_lead + 8.0)
    d_avail = max(0.0, d_rel - d_buffer)
    v_safe = math.sqrt(v_lead * v_lead + 2.0 * LEAD_COMFORT_DECEL_MS2 * d_avail)
    lead_floor_ms = self._lead_floor_ms(driver_set_ms, is_metric)
    return min(driver_set_ms, max(lead_floor_ms, v_safe))

  @staticmethod
  def _pre_active_frames(direction: str) -> int:
    timer = DECREASE_INACTIVE_TIMER if direction == "decreasing" else INCREASE_INACTIVE_TIMER
    return max(1, int(round(timer / DT_CTRL)))

  @staticmethod
  def _send_button_for_state(state: str) -> int:
    if state == "increasing":
      return SEND_BUTTON_INCREASE
    if state == "decreasing":
      return SEND_BUTTON_DECREASE
    return SEND_BUTTON_NONE

  def _desired_state(self, target_ms: float, cluster_ms: float, driver_set_ms: float, is_metric: bool,
                     *, hold_increase: bool = False, min_speed_ms: float = MIN_SPEED) -> tuple[str, int, int]:
    speed_conv = MS_TO_KPH if is_metric else MS_TO_MPH
    v_target = round(target_ms * speed_conv)
    v_cluster = round(cluster_ms * speed_conv)
    v_driver = round(driver_set_ms * speed_conv)
    v_min = math.ceil(min_speed_ms * speed_conv - 1e-9)

    can_decrease_cont = v_target < v_cluster and v_cluster > v_min
    can_decrease_start = target_ms < cluster_ms - DECREASE_HYSTERESIS_MS and can_decrease_cont
    can_increase_cont = (not hold_increase) and v_target > v_cluster and v_cluster < v_driver
    restoring_to_driver = (
      self._modified_set_speed
      and target_ms >= driver_set_ms - RESTORE_TOLERANCE_MS
      and can_increase_cont
    )
    can_increase_start = (target_ms > cluster_ms + HYSTERESIS_MS and can_increase_cont) or restoring_to_driver

    if self.state == "decreasing":
      if can_decrease_cont:
        return "decreasing", v_cluster, v_driver
      return ("increasing" if can_increase_start else "holding"), v_cluster, v_driver
    if self.state == "increasing":
      if can_increase_cont:
        return "increasing", v_cluster, v_driver
      return ("decreasing" if can_decrease_start else "holding"), v_cluster, v_driver

    if can_decrease_start:
      return "decreasing", v_cluster, v_driver
    if can_increase_start:
      return "increasing", v_cluster, v_driver
    return "holding", v_cluster, v_driver

  def _arm_pre_active(self, desired_state: str) -> None:
    if desired_state == "holding":
      self.state = "holding"
      self._pre_active_dir = ""
      self.pre_active_timer = 0
      return
    self.state = "preActive"
    self._pre_active_dir = desired_state
    self.pre_active_timer = self._pre_active_frames(desired_state)

  def _step_state_machine(self, desired_state: str) -> int:
    if not self.is_ready:
      self.state = "inactive"
      self._pre_active_dir = ""
      self.pre_active_timer = 0
    elif self.state == "inactive":
      if not self.is_ready_prev:
        self._arm_pre_active(desired_state)
    elif self.state == "preActive":
      if desired_state == "holding":
        self.state = "holding"
        self._pre_active_dir = ""
        self.pre_active_timer = 0
      elif desired_state != self._pre_active_dir:
        self._arm_pre_active(desired_state)
      else:
        self.pre_active_timer = max(0, self.pre_active_timer - 1)
        if self.pre_active_timer <= 0:
          self.state = desired_state
          self._pre_active_dir = ""
    elif self.state == "holding":
      if desired_state != "holding":
        self._arm_pre_active(desired_state)
    elif self.state != desired_state:
      if desired_state == "holding":
        self.state = "holding"
        self._pre_active_dir = ""
        self.pre_active_timer = 0
      else:
        self._arm_pre_active(desired_state)

    return self._send_button_for_state(self.state)

  def update(self, cs, cc, sm, now_ns: int, *, is_metric: bool = False) -> int:
    if not self._enabled:
      self.reset()
      return SEND_BUTTON_NONE

    if type(now_ns) is not int or now_ns <= 0:
      self.reset()
      return SEND_BUTTON_NONE
    if self._last_now_ns > 0 and now_ns < self._last_now_ns:
      self.reset()
    self._last_now_ns = now_ns

    cruise = getattr(cs, "cruiseState", None)
    engaged = bool(getattr(cc, "enabled", False) and cruise is not None and getattr(cruise, "enabled", False))
    if not engaged:
      self.reset()
      return SEND_BUTTON_NONE

    cluster_ms = _cluster_speed_ms(cs)
    if not self._was_engaged or self.driver_set_speed_ms is None:
      initial = cluster_ms if cluster_ms > 0.0 else _finite_positive(getattr(cs, "vEgo", 0.0))
      self.driver_set_speed_ms = initial if initial > 0.0 else None
      self._was_engaged = True
      self._modified_set_speed = False
      self._reset_curve_and_pulse()

    manual_paused = self._process_manual_buttons(cs, now_ns, cluster_ms)
    if self._manual_speed_sync:
      if cluster_ms > 0.0:
        self._driver_set_speed_ms_set(cluster_ms)
      if not manual_paused:
        self._manual_speed_sync = False

    cc_cruise = getattr(cc, "cruiseControl", None)
    paused = (
      manual_paused
      or bool(getattr(cs, "gasPressed", False))
      or bool(getattr(cs, "brakePressed", False))
      or not bool(getattr(cs, "canValid", False))
      or bool(getattr(cs, "canTimeout", False))
      or bool(getattr(cc_cruise, "override", False))
      or bool(getattr(cc_cruise, "cancel", False))
      or bool(getattr(cc_cruise, "resume", False))
      or bool(getattr(cs, "accFaulted", False))
      or bool(getattr(cs, "standstill", False))
    )
    if paused:
      self._reset_curve_and_pulse()
      return SEND_BUTTON_NONE

    driver_set_ms = self.driver_set_speed_ms
    if driver_set_ms is None or driver_set_ms <= 0.0 or cluster_ms <= 0.0:
      self._reset_curve_and_pulse()
      return SEND_BUTTON_NONE

    curve_floor_ms = min(MIN_SPEED, driver_set_ms)
    lead_floor_ms = self._lead_floor_ms(driver_set_ms, is_metric)
    vision_curve_ms = self._update_curve_target(cs, sm, now_ns, driver_set_ms)
    map_curve_ms = self._update_map_curve_target(sm, now_ns, driver_set_ms)
    curve_target_ms = min(vision_curve_ms, map_curve_ms)
    lead_target_ms = self._update_lead_target(sm, now_ns, driver_set_ms, is_metric=is_metric)
    lead_limited = lead_target_ms < curve_target_ms
    active_floor_ms = lead_floor_ms if lead_limited else curve_floor_ms
    target_ms = lead_target_ms if lead_limited else curve_target_ms
    # Never request a speed above the driver's baseline set speed.
    target_ms = min(driver_set_ms, max(active_floor_ms, target_ms))

    # Hold off ramping back up after any slowdown so back-to-back turns (S-curves)
    # and brief lead flickers don't surge.
    if curve_target_ms < driver_set_ms - DECREASE_HYSTERESIS_MS:
      self._release_hold_until_ns = max(self._release_hold_until_ns, now_ns + CURVE_RELEASE_HOLD_NS)
    if lead_target_ms < driver_set_ms - DECREASE_HYSTERESIS_MS:
      self._release_hold_until_ns = max(self._release_hold_until_ns, now_ns + LEAD_RELEASE_HOLD_NS)
    hold_increase = now_ns < self._release_hold_until_ns

    self.is_ready = True
    desired_state, v_cluster, v_driver = self._desired_state(
      target_ms, cluster_ms, driver_set_ms, is_metric,
      hold_increase=hold_increase, min_speed_ms=active_floor_ms,
    )
    cmd = self._step_state_machine(desired_state)
    self.is_ready_prev = self.is_ready

    if cmd == SEND_BUTTON_DECREASE:
      self._modified_set_speed = True
      hold_ns = LEAD_RELEASE_HOLD_NS if lead_limited else CURVE_RELEASE_HOLD_NS
      self._release_hold_until_ns = max(self._release_hold_until_ns, now_ns + hold_ns)
    elif v_cluster >= v_driver:
      self._modified_set_speed = False

    return cmd
