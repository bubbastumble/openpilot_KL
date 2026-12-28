"""Pure-Python unit tests for JEEP_CHEROKEE_5TH_GEN Redneck Curve Cruise."""

from types import SimpleNamespace
import math
import unittest

from openpilot.starpilot.car.cusw_curve_cruise import (
  CURVE_RELEASE_HOLD_NS,
  CUSW_FINGERPRINT,
  CuswCurveCruise,
  DECREASE_INACTIVE_TIMER,
  DT_CTRL,
  INCREASE_INACTIVE_TIMER,
  KPH_TO_MS,
  LEAD_COMFORT_DECEL_MS2,
  LEAD_CONFIRM_NS,
  LEAD_MIN_SPEED_KPH,
  LEAD_MIN_SPEED_MPH,
  LEAD_RELEASE_HOLD_NS,
  MANUAL_BUTTON_HOLD_MAX_NS,
  MANUAL_BUTTON_INACTIVE_NS,
  MAPD_MAX_AGE_NS,
  MODEL_MAX_AGE_NS,
  MS_TO_KPH,
  MS_TO_MPH,
  RADAR_MAX_AGE_NS,
  SEND_BUTTON_DECREASE,
  SEND_BUTTON_INCREASE,
  SEND_BUTTON_NONE,
  is_supported,
)
from openpilot.starpilot.curve_speed.target import MIN_SPEED

MPH_TO_MS = 1.609344 / 3.6
DT_CTRL_NS = int(round(DT_CTRL * 1e9))
DT_MDL_NS = 50_000_000


class _FakeEnum:
  def __init__(self, raw: int):
    self.raw = raw


def _make_cs(
  *,
  speed_cluster_ms: float = 65.0 * MPH_TO_MS,
  speed_ms: float | None = None,
  v_ego: float = 65.0 * MPH_TO_MS,
  enabled: bool = True,
  gas_pressed: bool = False,
  brake_pressed: bool = False,
  can_valid: bool = True,
  can_timeout: bool = False,
  acc_faulted: bool = False,
  standstill: bool = False,
  button_events: list | None = None,
):
  return SimpleNamespace(
    cruiseState=SimpleNamespace(
      enabled=enabled,
      speedCluster=speed_cluster_ms,
      speed=speed_cluster_ms if speed_ms is None else speed_ms,
    ),
    vEgo=v_ego,
    gasPressed=gas_pressed,
    brakePressed=brake_pressed,
    canValid=can_valid,
    canTimeout=can_timeout,
    accFaulted=acc_faulted,
    standstill=standstill,
    buttonEvents=button_events or [],
  )


def _make_cc(*, enabled: bool = True, override: bool = False, cancel: bool = False, resume: bool = False):
  return SimpleNamespace(
    enabled=enabled,
    cruiseControl=SimpleNamespace(override=override, cancel=cancel, resume=resume),
  )


def _make_model(curvature: float, *, speed_ms: float = 29.0, distance_m: float = 40.0, points: int = 10):
  distances = [distance_m * i / (points - 1) for i in range(points)]
  rates = [curvature * speed_ms for _ in range(points)]
  velocities = [speed_ms for _ in range(points)]
  return SimpleNamespace(
    orientationRate=SimpleNamespace(z=rates),
    velocity=SimpleNamespace(x=velocities),
    position=SimpleNamespace(x=distances),
  )


def _make_lead(
  *,
  present: bool = True,
  d_rel: float = 80.0,
  v_lead: float = 0.1,
  radar: bool = True,
  model_prob: float = 0.9,
):
  return SimpleNamespace(
    present=present,
    dRel=d_rel,
    vLead=v_lead,
    radar=radar,
    modelProb=model_prob,
  )


def _make_mapd(
  *,
  tile_loaded: bool = True,
  road_status: object = "matchedLimit",
  map_curve_speed: float = 0.0,
):
  return SimpleNamespace(
    tileLoaded=tile_loaded,
    roadStatus=road_status,
    mapCurveSpeed=map_curve_speed,
  )


def _make_sm(
  *,
  model=None,
  model_ns: int = 0,
  seen: bool = True,
  valid: bool = True,
  include_radar: bool = False,
  lead=None,
  radar_ns: int = 0,
  radar_seen: bool = True,
  radar_valid: bool = True,
  include_mapd: bool = False,
  mapd=None,
  mapd_ns: int = 0,
  mapd_seen: bool = True,
  mapd_valid: bool = True,
):
  return _FakeSubMaster(
    model=model,
    model_ns=model_ns,
    seen=seen,
    valid=valid,
    include_radar=include_radar,
    lead=lead,
    radar_ns=radar_ns,
    radar_seen=radar_seen,
    radar_valid=radar_valid,
    include_mapd=include_mapd,
    mapd=mapd,
    mapd_ns=mapd_ns,
    mapd_seen=mapd_seen,
    mapd_valid=mapd_valid,
  )


class _FakeSubMaster:
  def __init__(
    self,
    *,
    model=None,
    model_ns: int = 0,
    seen: bool = True,
    valid: bool = True,
    include_radar: bool = False,
    lead=None,
    radar_ns: int = 0,
    radar_seen: bool = True,
    radar_valid: bool = True,
    include_mapd: bool = False,
    mapd=None,
    mapd_ns: int = 0,
    mapd_seen: bool = True,
    mapd_valid: bool = True,
  ):
    self.seen = {"modelV2": seen}
    self.valid = {"modelV2": valid}
    self.logMonoTime = {"modelV2": model_ns}
    self._model = model
    self._include_radar = include_radar
    self._radar = SimpleNamespace(leadOne=lead) if lead is not None else SimpleNamespace(leadOne=None)
    if include_radar:
      self.seen["radarState"] = radar_seen
      self.valid["radarState"] = radar_valid
      self.logMonoTime["radarState"] = radar_ns
    self._include_mapd = include_mapd
    self._mapd = mapd
    if include_mapd:
      self.seen["mapdOut"] = mapd_seen
      self.valid["mapdOut"] = mapd_valid
      self.logMonoTime["mapdOut"] = mapd_ns

  def __getitem__(self, key: str):
    if key == "modelV2":
      return self._model
    if key == "radarState" and self._include_radar:
      return self._radar
    if key == "mapdOut" and self._include_mapd:
      return self._mapd
    raise KeyError(key)


class TestCuswCurveCruise(unittest.TestCase):
  def test_platform_gating(self):
    self.assertTrue(is_supported(SimpleNamespace(carFingerprint=CUSW_FINGERPRINT)))
    self.assertFalse(is_supported(SimpleNamespace(carFingerprint="JEEP_GRAND_CHEROKEE_2019")))
    self.assertFalse(is_supported(SimpleNamespace(carFingerprint="CHRYSLER_PACIFICA_2020")))

  def test_live_toggle_off_resets_and_outputs_zero(self):
    ctrl = CuswCurveCruise(enabled=False)
    t = 1_000_000_000
    sm = _make_sm(model=_make_model(0.01), model_ns=t)
    cs = _make_cs()
    cc = _make_cc()
    self.assertEqual(ctrl.update(cs, cc, sm, t, is_metric=False), SEND_BUTTON_NONE)
    self.assertIsNone(ctrl.driver_set_speed_ms)

    # Enable live while already cruising: locks current cluster speed
    ctrl.set_enabled(True)
    for i in range(40):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      sm = _make_sm(model=_make_model(0.01), model_ns=model_ns)
      cmd = ctrl.update(cs, cc, sm, now, is_metric=False)
    self.assertEqual(cmd, SEND_BUTTON_DECREASE)
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, 65.0 * MPH_TO_MS)

    # Disable live: immediately outputs 0 and clears baseline speed
    ctrl.set_enabled(False)
    self.assertEqual(ctrl.update(cs, cc, sm, now + DT_CTRL_NS, is_metric=False), SEND_BUTTON_NONE)
    self.assertIsNone(ctrl.driver_set_speed_ms)
    self.assertEqual(ctrl.state, "inactive")

    # Re-enable live at a new cluster speed: locks the new speed, never stale 65 mph
    cs_new = _make_cs(speed_cluster_ms=55.0 * MPH_TO_MS, v_ego=55.0 * MPH_TO_MS)
    ctrl.set_enabled(True)
    self.assertEqual(ctrl.update(cs_new, cc, _make_sm(model=_make_model(0.0), model_ns=now + 2 * DT_CTRL_NS), now + 2 * DT_CTRL_NS), SEND_BUTTON_NONE)
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, 55.0 * MPH_TO_MS)

  def test_engagement_locks_cluster_speed_with_vego_fallback(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 2_000_000_000
    sm = _make_sm(model=_make_model(0.0), model_ns=t)
    cs_zero_cluster = _make_cs(speed_cluster_ms=0.0, speed_ms=0.0, v_ego=24.0)
    self.assertEqual(ctrl.update(cs_zero_cluster, _make_cc(), sm, t), SEND_BUTTON_NONE)
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, 24.0)

    # Disengage resets, re-engage locks cluster speed when available
    self.assertEqual(ctrl.update(_make_cs(enabled=False), _make_cc(enabled=False), sm, t + DT_CTRL_NS), SEND_BUTTON_NONE)
    self.assertIsNone(ctrl.driver_set_speed_ms)
    cs_cluster = _make_cs(speed_cluster_ms=28.0, v_ego=25.0)
    self.assertEqual(ctrl.update(cs_cluster, _make_cc(), sm, t + 2 * DT_CTRL_NS), SEND_BUTTON_NONE)
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, 28.0)

  def test_straight_road_noise_never_taps_buttons(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cs = _make_cs(speed_cluster_ms=100.0 * KPH_TO_MS, v_ego=100.0 * KPH_TO_MS)
    # Gentle curvature whose envelope is within 1.5 kph of 100 kph
    for i in range(100):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      sm = _make_sm(model=_make_model(0.0008, speed_ms=100.0 * KPH_TO_MS), model_ns=model_ns)
      self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=True), SEND_BUTTON_NONE)

  def test_curve_decel_then_restore_exact_driver_speed_metric_and_imperial(self):
    for is_metric, set_val, conv in ((True, 100.0, KPH_TO_MS), (False, 65.0, MPH_TO_MS)):
      with self.subTest(is_metric=is_metric):
        ctrl = CuswCurveCruise(enabled=True)
        t = 5_000_000_000
        cluster = set_val
        cc = _make_cc()
        saw_decel = False
        saw_accel = False
        decel_delay_frames = None
        accel_delay_frames = None
        decel_armed_at = None
        accel_armed_at = None

        # Phase 1: tight curve ahead (0.015 rad/m)
        for i in range(250):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          cs = _make_cs(speed_cluster_ms=cluster * conv, v_ego=cluster * conv)
          sm = _make_sm(model=_make_model(0.015, speed_ms=cluster * conv, distance_m=30.0), model_ns=model_ns)
          cmd = ctrl.update(cs, cc, sm, now, is_metric=is_metric)
          if ctrl.state == "preActive" and decel_armed_at is None:
            decel_armed_at = i
          if cmd == SEND_BUTTON_DECREASE:
            if not saw_decel:
              decel_delay_frames = i - decel_armed_at
            saw_decel = True
            # Simulate cluster stepping down once per 6 frames (60ms, matching carcontroller)
            if i % 6 == 0:
              cluster = max(cluster - 1.0, 1.0)
          self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
          self.assertLessEqual(cluster, set_val)

        self.assertTrue(saw_decel)
        self.assertEqual(decel_delay_frames, int(round(DECREASE_INACTIVE_TIMER / DT_CTRL)))
        low_cluster = cluster
        self.assertLess(low_cluster, set_val - 5.0)
        self.assertGreaterEqual(low_cluster * conv, MIN_SPEED)

        # Phase 2: straight road after curve -> holds for 1.0s then restores cleanly back to exact driver set speed
        t2 = t + 250 * DT_CTRL_NS
        for i in range(1000):
          now = t2 + i * DT_CTRL_NS
          model_ns = t2 + (i // 5) * DT_MDL_NS
          cs = _make_cs(speed_cluster_ms=cluster * conv, v_ego=cluster * conv)
          sm = _make_sm(model=_make_model(0.0, speed_ms=cluster * conv, distance_m=40.0), model_ns=model_ns)
          cmd = ctrl.update(cs, cc, sm, now, is_metric=is_metric)
          if ctrl.state == "preActive" and accel_armed_at is None and cmd == SEND_BUTTON_NONE:
            accel_armed_at = i
          if cmd == SEND_BUTTON_INCREASE:
            if not saw_accel:
              accel_delay_frames = i - accel_armed_at
            saw_accel = True
            if i % 6 == 0:
              cluster += 1.0
          self.assertLessEqual(cluster, set_val)

        self.assertTrue(saw_accel)
        self.assertEqual(accel_delay_frames, int(round(INCREASE_INACTIVE_TIMER / DT_CTRL)))
        self.assertEqual(round(cluster), round(set_val))
        # Confirm it holds silently at driver_set_speed without hunting
        self.assertEqual(ctrl.state, "holding")

  def test_never_below_min_speed_and_never_above_low_driver_set_speed(self):
    # Extreme hairpin from 60 mph: never drops below MIN_SPEED (25 mph)
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cluster_mph = 60.0
    cc = _make_cc()
    for i in range(1200):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS)
      sm = _make_sm(model=_make_model(0.1, speed_ms=max(cluster_mph * MPH_TO_MS, 5.0), distance_m=10.0), model_ns=model_ns)
      cmd = ctrl.update(cs, cc, sm, now, is_metric=False)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_mph -= 1.0
      self.assertGreaterEqual(cluster_mph, 25.0)
      self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
    self.assertEqual(cluster_mph, 25.0)

    # Low driver set speed below MIN_SPEED (20 mph): never accelerates to 25 mph and never decelerates
    ctrl.reset()
    cluster_mph = 20.0
    for i in range(100):
      now = t + (1200 + i) * DT_CTRL_NS
      model_ns = t + ((1200 + i) // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS)
      sm = _make_sm(model=_make_model(0.05, speed_ms=cluster_mph * MPH_TO_MS, distance_m=10.0), model_ns=model_ns)
      self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=False), SEND_BUTTON_NONE)

  def test_manual_button_press_syncs_and_pauses_without_fighting_driver(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cluster_mph = 65.0

    # Slow down slightly for a curve first
    for i in range(60):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS)
      sm = _make_sm(model=_make_model(0.015, speed_ms=cluster_mph * MPH_TO_MS, distance_m=30.0), model_ns=model_ns)
      cmd = ctrl.update(cs, cc, sm, now, is_metric=False)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_mph -= 1.0
    self.assertLess(cluster_mph, 65.0)

    # Driver taps decelCruise (capnp raw=4) -> immediately pauses and tracks new cluster speed
    t_press = t + 60 * DT_CTRL_NS
    new_cluster_mph = cluster_mph - 5.0
    press_event = SimpleNamespace(type=_FakeEnum(4), pressed=True)
    cs_press = _make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS, button_events=[press_event])
    sm = _make_sm(model=_make_model(0.0, speed_ms=cluster_mph * MPH_TO_MS), model_ns=t_press)
    self.assertEqual(ctrl.update(cs_press, cc, sm, t_press, is_metric=False), SEND_BUTTON_NONE)

    # Release at +0.08s; cluster catches up to -5 mph at +0.15s during 0.6s cooldown
    t_rel = t_press + 80_000_000
    rel_event = SimpleNamespace(type=_FakeEnum(4), pressed=False)
    for k in range(1, 68):
      now = t_press + k * DT_CTRL_NS
      events = [rel_event] if now == t_rel else []
      shown_mph = new_cluster_mph if now >= t_press + 150_000_000 else cluster_mph
      cs = _make_cs(speed_cluster_ms=shown_mph * MPH_TO_MS, v_ego=shown_mph * MPH_TO_MS, button_events=events)
      sm = _make_sm(model=_make_model(0.0, speed_ms=shown_mph * MPH_TO_MS), model_ns=now)
      cmd = ctrl.update(cs, cc, sm, now, is_metric=False)
      self.assertEqual(cmd, SEND_BUTTON_NONE)

    # After cooldown expires (t_rel + 0.6s), driver's new speed is locked and Redneck does NOT accel back to 65
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, new_cluster_mph * MPH_TO_MS)
    for k in range(68, 120):
      now = t_press + k * DT_CTRL_NS
      cs = _make_cs(speed_cluster_ms=new_cluster_mph * MPH_TO_MS, v_ego=new_cluster_mph * MPH_TO_MS)
      sm = _make_sm(model=_make_model(0.0, speed_ms=new_cluster_mph * MPH_TO_MS), model_ns=now)
      self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=False), SEND_BUTTON_NONE)

  def test_manual_button_hold_and_missed_release_recovery(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    sm = _make_sm(model=_make_model(0.015, speed_ms=29.0, distance_m=30.0), model_ns=t)
    ctrl.update(_make_cs(), cc, sm, t, is_metric=False)

    # Hold accelCruise (str) for 1.5s: stays paused during hold and 0.6s post-release
    press = SimpleNamespace(type="accelCruise", pressed=True)
    rel = SimpleNamespace(type="accelCruise", pressed=False)
    ctrl.update(_make_cs(button_events=[press]), cc, sm, t + DT_CTRL_NS, is_metric=False)
    self.assertEqual(
      ctrl.update(_make_cs(speed_cluster_ms=70.0 * MPH_TO_MS, v_ego=70.0 * MPH_TO_MS), cc, _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=t + 1_500_000_000), t + 1_500_000_000),
      SEND_BUTTON_NONE,
    )
    self.assertAlmostEqual(ctrl.driver_set_speed_ms, 70.0 * MPH_TO_MS)
    t_rel = t + 1_510_000_000
    ctrl.update(_make_cs(speed_cluster_ms=70.0 * MPH_TO_MS, v_ego=70.0 * MPH_TO_MS, button_events=[rel]), cc, _make_sm(model=_make_model(0.0), model_ns=t_rel), t_rel)
    self.assertEqual(
      ctrl.update(_make_cs(speed_cluster_ms=70.0 * MPH_TO_MS, v_ego=70.0 * MPH_TO_MS), cc, _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=t_rel + MANUAL_BUTTON_INACTIVE_NS - DT_CTRL_NS), t_rel + MANUAL_BUTTON_INACTIVE_NS - DT_CTRL_NS),
      SEND_BUTTON_NONE,
    )

    # Missed release edge on setCruise auto-expires after MANUAL_BUTTON_HOLD_MAX_NS
    t_stuck = t_rel + 1_000_000_000
    ctrl.update(_make_cs(button_events=[SimpleNamespace(type="setCruise", pressed=True)]), cc, _make_sm(model=_make_model(0.0), model_ns=t_stuck), t_stuck)
    t_after = t_stuck + MANUAL_BUTTON_HOLD_MAX_NS + DT_CTRL_NS
    for i in range(25):
      now = t_after + i * DT_CTRL_NS
      model_ns = t_after + (i // 5) * DT_MDL_NS
      cmd = ctrl.update(_make_cs(), cc, _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=model_ns), now)
    self.assertEqual(cmd, SEND_BUTTON_DECREASE)

  def test_pause_conditions_immediately_output_zero(self):
    cases = [
      ("disengaged_cc", {}, {"enabled": False}),
      ("disengaged_cs", {"enabled": False}, {}),
      ("gas_pressed", {"gas_pressed": True}, {}),
      ("brake_pressed", {"brake_pressed": True}, {}),
      ("can_invalid", {"can_valid": False}, {}),
      ("can_timeout", {"can_timeout": True}, {}),
      ("acc_faulted", {"acc_faulted": True}, {}),
      ("standstill", {"standstill": True}, {}),
      ("cc_override", {}, {"override": True}),
      ("cc_cancel", {}, {"cancel": True}),
      ("cc_resume", {}, {"resume": True}),
    ]
    for label, cs_kw, cc_kw in cases:
      with self.subTest(case=label):
        ctrl = CuswCurveCruise(enabled=True)
        t = 1_000_000_000
        # Prime into active decreasing state
        for i in range(30):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          cmd = ctrl.update(_make_cs(), _make_cc(), _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=model_ns), now)
        self.assertEqual(cmd, SEND_BUTTON_DECREASE)

        # Trigger pause condition -> immediate 0
        now = t + 30 * DT_CTRL_NS
        self.assertEqual(
          ctrl.update(_make_cs(**cs_kw), _make_cc(**cc_kw), _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=now), now),
          SEND_BUTTON_NONE,
        )
        self.assertEqual(ctrl.state, "inactive")

  def test_stale_or_invalid_model_falls_back_to_driver_set_speed(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    # Stale model (> 500ms old) never invents slowdowns
    for i in range(40):
      now = t + i * DT_CTRL_NS
      sm = _make_sm(model=_make_model(0.05, distance_m=10.0), model_ns=t - MODEL_MAX_AGE_NS - 1)
      self.assertEqual(ctrl.update(_make_cs(), cc, sm, now), SEND_BUTTON_NONE)

    # Unseen / invalid / malformed model also falls back cleanly
    for sm_bad in (
      _make_sm(model=_make_model(0.05, distance_m=10.0), model_ns=t + 500_000_000, seen=False),
      _make_sm(model=_make_model(0.05, distance_m=10.0), model_ns=t + 500_000_000, valid=False),
      _make_sm(model=SimpleNamespace(), model_ns=t + 500_000_000),
      _make_sm(model=_make_model(math.nan, distance_m=10.0), model_ns=t + 500_000_000),
    ):
      now = t + 500_000_000
      self.assertEqual(ctrl.update(_make_cs(), cc, sm_bad, now), SEND_BUTTON_NONE)

    # While slowed in a curve, a sudden model gap (> 0.2s) resets filter cleanly and >0.5s recovers upward
    cluster_mph = 65.0
    t2 = t + 1_000_000_000
    for i in range(60):
      now = t2 + i * DT_CTRL_NS
      model_ns = t2 + (i // 5) * DT_MDL_NS
      cmd = ctrl.update(_make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS), cc, _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=model_ns), now)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_mph -= 1.0
    self.assertLess(cluster_mph, 65.0)

    # Model goes stale -> smoothly sends INCREASE back toward 65 mph once 1.0s curve hold expires
    t_stale = t2 + 60 * DT_CTRL_NS
    last_good_ns = t2 + 59 // 5 * DT_MDL_NS
    saw_restore = False
    for i in range(40):
      now = t_stale + 4_000_000_000 + i * DT_CTRL_NS
      cmd = ctrl.update(_make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS), cc, _make_sm(model=_make_model(0.015, distance_m=30.0), model_ns=last_good_ns), now)
      if cmd == SEND_BUTTON_INCREASE:
        saw_restore = True
    self.assertTrue(saw_restore)

  def test_model_timestamp_gap_above_max_step_resets_without_error(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cs = _make_cs()
    self.assertEqual(ctrl.update(cs, cc, _make_sm(model=_make_model(0.01), model_ns=t), t), SEND_BUTTON_NONE)
    # 0.35s gap (> MAX_STEP_SECONDS=0.2s, still <= MODEL_MAX_AGE_NS=0.5s)
    t_gap = t + 350_000_000
    self.assertEqual(ctrl.update(cs, cc, _make_sm(model=_make_model(0.01), model_ns=t_gap), t_gap), SEND_BUTTON_NONE)
    # Backwards model timestamp also resets safely
    t_back = t_gap + 10_000_000
    self.assertEqual(ctrl.update(cs, cc, _make_sm(model=_make_model(0.01), model_ns=t_gap - 50_000_000), t_back), SEND_BUTTON_NONE)

  def test_same_model_timestamp_does_not_double_step_filter(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cs = _make_cs(speed_cluster_ms=65.0 * MPH_TO_MS, v_ego=65.0 * MPH_TO_MS)
    cc = _make_cc()
    sm = _make_sm(model=_make_model(0.015, speed_ms=29.0, distance_m=30.0), model_ns=t)
    ctrl.update(cs, cc, sm, t)
    first_target = ctrl._target_ms
    for i in range(1, 5):
      ctrl.update(cs, cc, sm, t + i * DT_CTRL_NS)
      self.assertEqual(ctrl._target_ms, first_target)

  def test_speed_cluster_hysteresis_boundary_metric_and_imperial(self):
    ctrl = CuswCurveCruise(enabled=True)
    # 0.9 kph diff in metric: stays holding (DECREASE_HYSTERESIS_KPH = 1.0)
    ctrl.driver_set_speed_ms = 100.0 * KPH_TO_MS
    desired, _, _ = ctrl._desired_state(99.1 * KPH_TO_MS, 100.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, True)
    self.assertEqual(desired, "holding")
    # 1.2 kph diff in metric: starts decreasing earlier into curves
    desired, _, _ = ctrl._desired_state(98.8 * KPH_TO_MS, 100.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, True)
    self.assertEqual(desired, "decreasing")
    # Hold suppresses increase between back-to-back turns
    desired, _, _ = ctrl._desired_state(100.0 * KPH_TO_MS, 95.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, True, hold_increase=True)
    self.assertEqual(desired, "holding")
    # While already decreasing, continues down to integer match (99 vs 100)
    ctrl.state = "decreasing"
    desired, _, _ = ctrl._desired_state(99.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, True)
    self.assertEqual(desired, "decreasing")
    desired, _, _ = ctrl._desired_state(99.0 * KPH_TO_MS, 99.0 * KPH_TO_MS, 100.0 * KPH_TO_MS, True)
    self.assertEqual(desired, "holding")

    # Never commands increase above driver_set_speed_ms
    ctrl.state = "increasing"
    desired, _, _ = ctrl._desired_state(66.0 * MPH_TO_MS, 65.0 * MPH_TO_MS, 65.0 * MPH_TO_MS, False)
    self.assertEqual(desired, "holding")
    self.assertEqual(round(65.0 * MPH_TO_MS * MS_TO_MPH), 65)
    self.assertEqual(round(100.0 * KPH_TO_MS * MS_TO_KPH), 100)

  def test_hwy27_stopped_lead_steps_down_smoothly_to_30_kph_floor(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cluster_kph = 61.0
    ego_ms = 16.9
    straight = _make_model(0.0, speed_ms=ego_ms, distance_m=40.0)

    # Confirm Hwy 27 kinematic point (dRel=94.7m, vLead=0.1m/s -> ~47.7 km/h)
    expected_v_safe = math.sqrt(0.1 * 0.1 + 2.0 * LEAD_COMFORT_DECEL_MS2 * (94.7 - 15.0))
    self.assertAlmostEqual(expected_v_safe * MS_TO_KPH, 47.67, places=1)

    # Prime lead confirmation for LEAD_CONFIRM_NS at dRel=94.7m
    saw_decel = False
    for i in range(60):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=ego_ms)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=94.7, v_lead=0.1, radar=True, model_prob=0.95),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if i * DT_CTRL_NS < LEAD_CONFIRM_NS:
        self.assertEqual(cmd, SEND_BUTTON_NONE)
      elif cmd == SEND_BUTTON_DECREASE:
        saw_decel = True
        if i % 6 == 0:
          cluster_kph = max(cluster_kph - 1.0, 1.0)
      self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
    self.assertTrue(saw_decel)
    # At dRel=94.7m, target is ~48 km/h, so cluster steps down smoothly into the 50s/48 range (not straight to 30)
    self.assertLess(cluster_kph, 61.0)
    self.assertGreaterEqual(cluster_kph, 47.0)

    # Continue closing from dRel=94.7m -> 45m -> 20m: reaches 30 km/h and never drops below 30 km/h
    t2 = t + 60 * DT_CTRL_NS
    for i in range(500):
      now = t2 + i * DT_CTRL_NS
      model_ns = t2 + (i // 5) * DT_MDL_NS
      d_rel = max(20.0, 94.7 - i * 0.25)
      ego_ms = cluster_kph * KPH_TO_MS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=ego_ms)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=d_rel, v_lead=0.1, radar=True, model_prob=0.95),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
      self.assertGreaterEqual(cluster_kph, LEAD_MIN_SPEED_KPH)
      self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
    self.assertEqual(cluster_kph, LEAD_MIN_SPEED_KPH)

  def test_lead_imperial_floor_is_20_mph(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cluster_mph = 45.0
    straight = _make_model(0.0, speed_ms=cluster_mph * MPH_TO_MS, distance_m=40.0)
    for i in range(600):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_mph * MPH_TO_MS, v_ego=cluster_mph * MPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=25.0, v_lead=0.0, radar=True, model_prob=0.9),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=False)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_mph -= 1.0
      self.assertGreaterEqual(cluster_mph, LEAD_MIN_SPEED_MPH)
      self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
    self.assertEqual(cluster_mph, LEAD_MIN_SPEED_MPH)

  def test_lead_debounce_ignores_transient_blips(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cs = _make_cs(speed_cluster_ms=61.0 * KPH_TO_MS, v_ego=16.9)
    straight = _make_model(0.0, speed_ms=16.9, distance_m=40.0)

    # 1-frame and 0.24s blips never trigger decel
    for blip_frames in (1, int(round(LEAD_CONFIRM_NS / DT_CTRL_NS)) - 1):
      for i in range(blip_frames):
        now = t + i * DT_CTRL_NS
        sm = _make_sm(
          model=straight,
          model_ns=now,
          include_radar=True,
          lead=_make_lead(d_rel=45.0, v_lead=0.0, radar=True),
          radar_ns=now,
        )
        self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=True), SEND_BUTTON_NONE)
      # Lead drops for 1 frame -> confirmation timer resets
      t_drop = t + blip_frames * DT_CTRL_NS
      sm_empty = _make_sm(
        model=straight,
        model_ns=t_drop,
        include_radar=True,
        lead=_make_lead(present=False, d_rel=45.0, v_lead=0.0, radar=True),
        radar_ns=t_drop,
      )
      self.assertEqual(ctrl.update(cs, cc, sm_empty, t_drop, is_metric=True), SEND_BUTTON_NONE)
      t = t_drop + DT_CTRL_NS

  def test_lead_confidence_gating_radar_vs_vision(self):
    cc = _make_cc()
    cs = _make_cs(speed_cluster_ms=61.0 * KPH_TO_MS, v_ego=16.9)
    straight = _make_model(0.0, speed_ms=16.9, distance_m=40.0)

    # Vision-only low confidence (radar=False, modelProb=0.5) never triggers decel
    for label, lead, expect_decel in (
      ("vision_low_prob", _make_lead(d_rel=45.0, v_lead=0.0, radar=False, model_prob=0.5), False),
      ("vision_high_prob", _make_lead(d_rel=45.0, v_lead=0.0, radar=False, model_prob=0.8), True),
      ("radar_only_low_prob", _make_lead(d_rel=45.0, v_lead=0.0, radar=True, model_prob=0.1), True),
      ("out_of_range", _make_lead(d_rel=125.0, v_lead=0.0, radar=True, model_prob=0.95), False),
      ("negative_bad_vlead", _make_lead(d_rel=45.0, v_lead=-2.0, radar=True, model_prob=0.95), False),
      ("nan_distance", _make_lead(d_rel=math.nan, v_lead=0.0, radar=True, model_prob=0.95), False),
      ("small_negative_jitter", _make_lead(d_rel=45.0, v_lead=-0.4, radar=True, model_prob=0.95), True),
    ):
      with self.subTest(case=label):
        ctrl = CuswCurveCruise(enabled=True)
        t = 1_000_000_000
        saw_decel = False
        for i in range(45):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          sm = _make_sm(model=straight, model_ns=model_ns, include_radar=True, lead=lead, radar_ns=model_ns)
          if ctrl.update(cs, cc, sm, now, is_metric=True) == SEND_BUTTON_DECREASE:
            saw_decel = True
        self.assertEqual(saw_decel, expect_decel)

  def test_lead_clears_holds_briefly_then_restores_to_driver_set_speed(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    set_kph = 61.0
    cluster_kph = set_kph
    straight = _make_model(0.0, speed_ms=16.9, distance_m=40.0)

    # Slow down for a stopped lead first
    for i in range(120):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=45.0, v_lead=0.1, radar=True, model_prob=0.95),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
    self.assertLess(cluster_kph, set_kph - 10.0)

    # Lead clears -> must hold for LEAD_RELEASE_HOLD_NS before restoring to 61 km/h
    t_clear = t + 120 * DT_CTRL_NS
    first_increase_offset_ns = None
    for i in range(450):
      now = t_clear + i * DT_CTRL_NS
      model_ns = t_clear + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(present=False, d_rel=0.0, v_lead=0.0, radar=False, model_prob=0.0),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_INCREASE:
        if first_increase_offset_ns is None:
          first_increase_offset_ns = now - t_clear
        if i % 6 == 0:
          cluster_kph += 1.0
      self.assertLessEqual(cluster_kph, set_kph)

    self.assertIsNotNone(first_increase_offset_ns)
    self.assertGreaterEqual(first_increase_offset_ns, LEAD_RELEASE_HOLD_NS - DT_CTRL_NS)
    self.assertEqual(round(cluster_kph), round(set_kph))
    self.assertEqual(ctrl.state, "holding")

    # Lead pulling away faster than driver_set_ms also releases smoothly
    t_fast = t_clear + 450 * DT_CTRL_NS
    for i in range(45):
      now = t_fast + i * DT_CTRL_NS
      sm_fast = _make_sm(
        model=straight,
        model_ns=now,
        include_radar=True,
        lead=_make_lead(d_rel=30.0, v_lead=20.0, radar=True, model_prob=0.95),
        radar_ns=now,
      )
      self.assertEqual(ctrl.update(_make_cs(speed_cluster_ms=set_kph * KPH_TO_MS, v_ego=16.9), cc, sm_fast, now, is_metric=True), SEND_BUTTON_NONE)

  def test_lead_overridden_by_manual_button_gas_and_brake(self):
    for label, pause_kw in (
      ("gas_pressed", {"gas_pressed": True}),
      ("brake_pressed", {"brake_pressed": True}),
      ("manual_decel", {"button_events": [SimpleNamespace(type="decelCruise", pressed=True)]}),
    ):
      with self.subTest(case=label):
        ctrl = CuswCurveCruise(enabled=True)
        t = 1_000_000_000
        cc = _make_cc()
        cs = _make_cs(speed_cluster_ms=61.0 * KPH_TO_MS, v_ego=16.9)
        straight = _make_model(0.0, speed_ms=16.9, distance_m=40.0)
        for i in range(40):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          sm = _make_sm(
            model=straight,
            model_ns=model_ns,
            include_radar=True,
            lead=_make_lead(d_rel=45.0, v_lead=0.0, radar=True, model_prob=0.95),
            radar_ns=model_ns,
          )
          cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
        self.assertEqual(cmd, SEND_BUTTON_DECREASE)

        now = t + 40 * DT_CTRL_NS
        cs_pause = _make_cs(speed_cluster_ms=61.0 * KPH_TO_MS, v_ego=16.9, **pause_kw)
        sm = _make_sm(
          model=straight,
          model_ns=now,
          include_radar=True,
          lead=_make_lead(d_rel=45.0, v_lead=0.0, radar=True, model_prob=0.95),
          radar_ns=now,
        )
        self.assertEqual(ctrl.update(cs_pause, cc, sm, now, is_metric=True), SEND_BUTTON_NONE)
        self.assertEqual(ctrl.state, "inactive")
        self.assertEqual(ctrl._lead_confirm_start_ns, 0)

  def test_missing_stale_or_invalid_radar_degrades_to_curve_only(self):
    cc = _make_cc()
    cs = _make_cs(speed_cluster_ms=100.0 * KPH_TO_MS, v_ego=100.0 * KPH_TO_MS)
    curve = _make_model(0.015, speed_ms=100.0 * KPH_TO_MS, distance_m=30.0)
    t = 2_000_000_000

    for label, sm_kw in (
      ("missing_radar", {"include_radar": False}),
      ("unseen_radar", {"include_radar": True, "radar_seen": False, "lead": _make_lead(d_rel=30.0, v_lead=0.0)}),
      ("invalid_radar", {"include_radar": True, "radar_valid": False, "lead": _make_lead(d_rel=30.0, v_lead=0.0)}),
      ("stale_radar", {"include_radar": True, "lead": _make_lead(d_rel=30.0, v_lead=0.0), "radar_ns": t - RADAR_MAX_AGE_NS - 1}),
    ):
      with self.subTest(case=label):
        ctrl = CuswCurveCruise(enabled=True)
        # Straight road: bad radar never causes spurious decel
        straight = _make_model(0.0, speed_ms=100.0 * KPH_TO_MS, distance_m=40.0)
        for i in range(40):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          kw = dict(sm_kw)
          if kw.get("include_radar") and "radar_ns" not in kw:
            kw["radar_ns"] = model_ns
          sm = _make_sm(model=straight, model_ns=model_ns, **kw)
          self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=True), SEND_BUTTON_NONE)

        # Curve road: curve slowdown still works with zero crashes
        saw_curve_decel = False
        for i in range(40, 120):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          kw = dict(sm_kw)
          if kw.get("include_radar") and "radar_ns" not in kw:
            kw["radar_ns"] = model_ns
          sm = _make_sm(model=curve, model_ns=model_ns, **kw)
          if ctrl.update(cs, cc, sm, now, is_metric=True) == SEND_BUTTON_DECREASE:
            saw_curve_decel = True
        self.assertTrue(saw_curve_decel)

  def test_lead_floor_does_not_lower_curve_floor_and_combined_takes_min(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    cluster_kph = 61.0
    # Simultaneous tight curve (~40.2 km/h floor) and close stopped lead (~30 km/h floor) -> reaches 30 km/h
    curve = _make_model(0.1, speed_ms=16.9, distance_m=15.0)
    for i in range(600):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=curve,
        model_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=30.0, v_lead=0.0, radar=True, model_prob=0.95),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
      self.assertGreaterEqual(cluster_kph, LEAD_MIN_SPEED_KPH)
    self.assertEqual(cluster_kph, LEAD_MIN_SPEED_KPH)

    # Curve alone (no lead) still respects MIN_SPEED floor (~40.2 km/h -> 41 km/h metric)
    ctrl.reset()
    cluster_kph = 61.0
    for i in range(600):
      now = t + (600 + i) * DT_CTRL_NS
      model_ns = t + ((600 + i) // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(model=curve, model_ns=model_ns, include_radar=False)
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
      self.assertGreaterEqual(cluster_kph * KPH_TO_MS, MIN_SPEED)
    self.assertEqual(cluster_kph, math.ceil(MIN_SPEED * MS_TO_KPH - 1e-9))

  def test_map_curve_slows_when_vision_straight_and_accepts_enum_forms(self):
    self.assertEqual(CURVE_RELEASE_HOLD_NS, 1_000_000_000)
    cc = _make_cc()
    for label, status in (
      ("str_matched_limit", "matchedLimit"),
      ("str_matched_no_limit", "matchedNoLimit"),
      ("raw_matched_limit", _FakeEnum(5)),
      ("raw_matched_no_limit", _FakeEnum(4)),
    ):
      with self.subTest(status=label):
        ctrl = CuswCurveCruise(enabled=True)
        t = 1_000_000_000
        cluster_kph = 100.0
        straight = _make_model(0.0, speed_ms=cluster_kph * KPH_TO_MS, distance_m=40.0)
        target_kph = 75.0
        saw_decel = False
        for i in range(300):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
          sm = _make_sm(
            model=straight,
            model_ns=model_ns,
            include_mapd=True,
            mapd=_make_mapd(tile_loaded=True, road_status=status, map_curve_speed=target_kph * KPH_TO_MS),
            mapd_ns=model_ns,
          )
          cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
          if cmd == SEND_BUTTON_DECREASE:
            saw_decel = True
            if i % 6 == 0:
              cluster_kph -= 1.0
          self.assertNotEqual(cmd, SEND_BUTTON_INCREASE)
          self.assertGreaterEqual(cluster_kph, target_kph)
        self.assertTrue(saw_decel)
        self.assertEqual(cluster_kph, target_kph)

  def test_map_curve_back_to_back_scurves_then_1s_restore(self):
    ctrl = CuswCurveCruise(enabled=True)
    t = 1_000_000_000
    cc = _make_cc()
    set_kph = 100.0
    cluster_kph = set_kph
    straight = _make_model(0.0, speed_ms=cluster_kph * KPH_TO_MS, distance_m=40.0)

    def step(now_ns: int, map_curve_kph: float) -> int:
      nonlocal cluster_kph
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=now_ns,
        include_mapd=True,
        mapd=_make_mapd(map_curve_speed=map_curve_kph * KPH_TO_MS),
        mapd_ns=now_ns,
      )
      return ctrl.update(cs, cc, sm, now_ns, is_metric=True)

    # First curve pulls speed down to 80 km/h
    for i in range(180):
      cmd = step(t + i * DT_CTRL_NS, 80.0)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
    self.assertEqual(cluster_kph, 80.0)

    # Brief 0.6s straight gap between S-curve apexes (< 1.0s hold): must not pulse increase
    t_gap = t + 180 * DT_CTRL_NS
    for i in range(60):
      self.assertNotEqual(step(t_gap + i * DT_CTRL_NS, 0.0), SEND_BUTTON_INCREASE)

    # Second curve holds speed down at 80 km/h
    t_c2 = t_gap + 60 * DT_CTRL_NS
    for i in range(50):
      self.assertNotEqual(step(t_c2 + i * DT_CTRL_NS, 80.0), SEND_BUTTON_INCREASE)

    # Final curve clears to 0 -> holds 1.0s, then restores cleanly back to 100 km/h
    t_clear = t_c2 + 50 * DT_CTRL_NS
    first_increase_offset_ns = None
    for i in range(400):
      now = t_clear + i * DT_CTRL_NS
      cmd = step(now, 0.0)
      if cmd == SEND_BUTTON_INCREASE:
        if first_increase_offset_ns is None:
          first_increase_offset_ns = now - t_clear
        if i % 6 == 0:
          cluster_kph += 1.0
      self.assertLessEqual(cluster_kph, set_kph)
    self.assertIsNotNone(first_increase_offset_ns)
    self.assertGreaterEqual(first_increase_offset_ns, CURVE_RELEASE_HOLD_NS - DT_CTRL_NS)
    self.assertLess(first_increase_offset_ns, CURVE_RELEASE_HOLD_NS + 300_000_000)
    self.assertEqual(round(cluster_kph), round(set_kph))
    self.assertEqual(ctrl.state, "holding")

  def test_missing_stale_invalid_or_unmatched_mapd_degrades_gracefully(self):
    cc = _make_cc()
    cs = _make_cs(speed_cluster_ms=100.0 * KPH_TO_MS, v_ego=100.0 * KPH_TO_MS)
    straight = _make_model(0.0, speed_ms=100.0 * KPH_TO_MS, distance_m=40.0)
    curve = _make_model(0.015, speed_ms=100.0 * KPH_TO_MS, distance_m=30.0)
    t = 5_000_000_000

    bad_cases = [
      ("missing_mapd", {"include_mapd": False}),
      ("unseen_mapd", {"include_mapd": True, "mapd_seen": False, "mapd": _make_mapd(map_curve_speed=15.0)}),
      ("invalid_mapd", {"include_mapd": True, "mapd_valid": False, "mapd": _make_mapd(map_curve_speed=15.0)}),
      ("stale_mapd", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=15.0), "mapd_ns": t - MAPD_MAX_AGE_NS - 1}),
      ("future_mapd", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=15.0), "mapd_ns": t + 10_000_000_000}),
      ("tile_unloaded", {"include_mapd": True, "mapd": _make_mapd(tile_loaded=False, map_curve_speed=15.0)}),
      ("status_unknown", {"include_mapd": True, "mapd": _make_mapd(road_status="unknown", map_curve_speed=15.0)}),
      ("status_no_gps", {"include_mapd": True, "mapd": _make_mapd(road_status="noGps", map_curve_speed=15.0)}),
      ("status_no_coverage", {"include_mapd": True, "mapd": _make_mapd(road_status="noCoverage", map_curve_speed=15.0)}),
      ("status_no_match", {"include_mapd": True, "mapd": _make_mapd(road_status="noMatch", map_curve_speed=15.0)}),
      ("status_raw_no_match", {"include_mapd": True, "mapd": _make_mapd(road_status=_FakeEnum(3), map_curve_speed=15.0)}),
      ("zero_speed", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=0.0)}),
      ("negative_speed", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=-5.0)}),
      ("nan_speed", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=math.nan)}),
      ("inf_speed", {"include_mapd": True, "mapd": _make_mapd(map_curve_speed=math.inf)}),
    ]
    for label, sm_kw in bad_cases:
      with self.subTest(case=label):
        ctrl = CuswCurveCruise(enabled=True)
        for i in range(30):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          kw = dict(sm_kw)
          if kw.get("include_mapd") and "mapd_ns" not in kw:
            kw["mapd_ns"] = model_ns
          sm = _make_sm(model=straight, model_ns=model_ns, **kw)
          self.assertEqual(ctrl.update(cs, cc, sm, now, is_metric=True), SEND_BUTTON_NONE)

        # Vision curve + lead still work normally while mapdOut is degraded.
        saw_decel = False
        for i in range(30, 100):
          now = t + i * DT_CTRL_NS
          model_ns = t + (i // 5) * DT_MDL_NS
          kw = dict(sm_kw)
          if kw.get("include_mapd") and "mapd_ns" not in kw:
            kw["mapd_ns"] = model_ns
          sm = _make_sm(
            model=curve,
            model_ns=model_ns,
            include_radar=True,
            lead=_make_lead(d_rel=45.0, v_lead=0.0, radar=True, model_prob=0.95),
            radar_ns=model_ns,
            **kw,
          )
          if ctrl.update(cs, cc, sm, now, is_metric=True) == SEND_BUTTON_DECREASE:
            saw_decel = True
        self.assertTrue(saw_decel)

  def test_combined_vision_map_lead_arbitration_and_floors(self):
    cc = _make_cc()
    t = 1_000_000_000

    # Map curve alone below MIN_SPEED still clamps to MIN_SPEED (41 km/h metric)
    ctrl = CuswCurveCruise(enabled=True)
    cluster_kph = 70.0
    straight = _make_model(0.0, speed_ms=cluster_kph * KPH_TO_MS, distance_m=40.0)
    for i in range(400):
      now = t + i * DT_CTRL_NS
      model_ns = t + (i // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_mapd=True,
        mapd=_make_mapd(map_curve_speed=5.0),
        mapd_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
      self.assertGreaterEqual(cluster_kph * KPH_TO_MS, MIN_SPEED)
    self.assertEqual(cluster_kph, math.ceil(MIN_SPEED * MS_TO_KPH - 1e-9))

    # Map curve tighter than vision curve -> map target wins
    ctrl.reset()
    cluster_kph = 100.0
    mild_vision = _make_model(0.002, speed_ms=cluster_kph * KPH_TO_MS, distance_m=40.0)
    for i in range(300):
      now = t + (400 + i) * DT_CTRL_NS
      model_ns = t + ((400 + i) // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=mild_vision,
        model_ns=model_ns,
        include_mapd=True,
        mapd=_make_mapd(map_curve_speed=65.0 * KPH_TO_MS),
        mapd_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
    self.assertEqual(cluster_kph, 65.0)

    # Vision curve tighter than map curve -> vision target wins
    ctrl.reset()
    cluster_kph = 100.0
    tight_vision = _make_model(0.015, speed_ms=cluster_kph * KPH_TO_MS, distance_m=30.0)
    for i in range(300):
      now = t + (700 + i) * DT_CTRL_NS
      model_ns = t + ((700 + i) // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=tight_vision,
        model_ns=model_ns,
        include_mapd=True,
        mapd=_make_mapd(map_curve_speed=90.0 * KPH_TO_MS),
        mapd_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
    self.assertLess(cluster_kph, 80.0)

    # Lead tighter than map curve (and below MIN_SPEED) -> lead wins down to 30 km/h
    ctrl.reset()
    cluster_kph = 70.0
    for i in range(500):
      now = t + (1000 + i) * DT_CTRL_NS
      model_ns = t + ((1000 + i) // 5) * DT_MDL_NS
      cs = _make_cs(speed_cluster_ms=cluster_kph * KPH_TO_MS, v_ego=cluster_kph * KPH_TO_MS)
      sm = _make_sm(
        model=straight,
        model_ns=model_ns,
        include_mapd=True,
        mapd=_make_mapd(map_curve_speed=5.0),
        mapd_ns=model_ns,
        include_radar=True,
        lead=_make_lead(d_rel=25.0, v_lead=0.0, radar=True, model_prob=0.95),
        radar_ns=model_ns,
      )
      cmd = ctrl.update(cs, cc, sm, now, is_metric=True)
      if cmd == SEND_BUTTON_DECREASE and i % 6 == 0:
        cluster_kph -= 1.0
      self.assertGreaterEqual(cluster_kph, LEAD_MIN_SPEED_KPH)
    self.assertEqual(cluster_kph, LEAD_MIN_SPEED_KPH)


if __name__ == "__main__":
  unittest.main()
