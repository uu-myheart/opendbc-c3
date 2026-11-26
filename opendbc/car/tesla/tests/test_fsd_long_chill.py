import unittest
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, DBC
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


class Actuators:
  def __init__(self, steer_angle=0.0, accel=0.0):
    self.steeringAngleDeg = steer_angle
    self.accel = accel

  def as_builder(self):
    return self


def make_cs(v_ego=20.0, cruise_enabled=True, stock_aeb=False, acc_max=2.0, acc_min=-1.0,
            counter=3, long_stack=3, long_counter=2, accel_fwd=1.5,
            jerk_t0t1=0.0, jerk_t1t2=0.0, autopark=False, steer_angle=0.0, v_cruise=0.0):
  out = structs.CarState()
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.vCruise = v_cruise
  out.steeringAngleDeg = steer_angle
  out.steeringTorque = 0.0
  out.cruiseState.enabled = cruise_enabled
  out.stockAeb = stock_aeb
  return SimpleNamespace(
    out=out,
    hands_on_level=0,
    das_control={
      "DAS_controlCounter": counter,
      "DAS_accelMax": acc_max,
      "DAS_accelMin": acc_min,
      "DAS_setSpeed": 80,
      "DAS_accState": 4,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": -1.0,
      "DAS_jerkMax": 1.0,
    },
    das_long_control=None if long_stack != 3 else {
      "DAS_longControlStack": long_stack,
      "DAS_longControlCounter": long_counter,
      "DAS_gearRequest": 0,
      "DAS_velocityProfile_accelFwd_t0": accel_fwd,
      "DAS_velocityProfile_jerkFwd_t0t1": jerk_t0t1,
      "DAS_velocityProfile_futureTargetSpeedFwd": 80.0,
      "DAS_velocityProfile_jerkFwd_t1t2": jerk_t1t2,
      "DAS_velocityProfile_maxAllowedTargetErrorReg": 0.0,
      "DAS_velocityProfile_calcDelay": 0.0,
    },
    das_steering_control={
      "DAS_steeringAngleRequest": 0.0,
      "DAS_steeringControlType": 0,
      "DAS_steeringHapticRequest": 0,
    },
    das_body_controls=None,
    autopilot_state=2,
    autopark=autopark,
  )


def make_cc(accel=0.0, long_active=False, cancel=False):
  return SimpleNamespace(
    latActive=False,
    actuators=Actuators(accel=accel),
    cruiseControl=SimpleNamespace(cancel=cancel),
    longActive=long_active,
  )


def make_cc_sp(lead_status=False, lead_drel=100.0, v_lead=0.0, radar=False, v_rel=0.0):
  return SimpleNamespace(
    cancelFsdAutoTurnSignal=False,
    kickAssNavigationBlocked=False,
    leadOne=SimpleNamespace(status=lead_status, dRel=lead_drel, vLead=v_lead, radar=radar, vRel=v_rel),
  )


class TestFsdLongChill(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}

  def controller(self, long_chill=True, alpha_long=True, jerk_limit=False, jerk_min=-3.0, jerk_max=3.0,
                 catch_up=False, kick_ass=False, keep_close=False, early_brake=False):
    CP_SP = structs.CarParamsSP()
    if long_chill:
      CP_SP.flags |= int(TeslaFlagsSP.FSD_LONG_CHILL)
    # 1.68 / 0.68 over 0-45: units 42, 17, 0, 9
    CP_SP.flags |= int(TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC)
    CP_SP.flags |= 42 << 8
    CP_SP.flags |= 17 << 15
    CP_SP.flags |= 0 << 22
    CP_SP.flags |= 9 << 27
    cc = CarController(self.dbc_names, self.CP, CP_SP)
    values = {
      "AlphaLongitudinalEnabled": alpha_long,
      "TeslaFsdLongChill": long_chill,
      "TeslaFsdJerkLimit": jerk_limit,
      "TeslaFsdJerkMin": str(jerk_min),
      "TeslaFsdJerkMax": str(jerk_max),
      "TeslaCatchUp": catch_up,
      "TeslaKickAss": kick_ass,
      "TeslaKeepClose": keep_close,
      "TeslaEarlyBrake": early_brake,
    }
    cc._params = SimpleNamespace(
      get_bool=lambda key: bool(values.get(key, False)),
      get=lambda key: values.get(key),
    )
    cc.update_params(cc._params)
    cc.jerk_limits = cc._load_209_jerk_limits()
    return cc

  def test_tesla_longitudinal_is_always_prepared(self):
    self.assertTrue(self.CP.openpilotLongitudinalControl)
    self.assertTrue(self.CP.alphaLongitudinalAvailable)

  @staticmethod
  def _long_addrs(sends):
    return [s[0] for s in sends if s[0] in (0x2B9, 0x209)]

  @staticmethod
  def _msg(sends, addr):
    return next(s for s in sends if s[0] == addr)

  def test_turn_signal_cancel_uses_carcontrolsp_decision(self):
    body = {
      "DAS_headlightRequest": 0,
      "DAS_wiperSpeed": 0,
      "DAS_turnIndicatorRequest": 1,
      "DAS_turnIndicatorRequestReason": 0,
      "DAS_bodyControlsCounter": 3,
    }
    for cancel, expected in ((False, False), (True, True)):
      cc = self.controller(False, alpha_long=False)
      CS = make_cs()
      CS.autopilot_state = 6
      CS.das_body_controls = body
      CC_SP = SimpleNamespace(cancelFsdAutoTurnSignal=cancel)
      _actuators, sends = cc.update(make_cc(), CC_SP, CS, 0)
      self.assertEqual(0x3E9 in [addr for addr, _dat, _bus in sends], expected)

  def test_bridge_preserves_stock_accel_in_2b9_and_209(self):
    cc = self.controller(True, alpha_long=False)
    CS = make_cs(acc_max=2.4, accel_fwd=2.4, v_ego=0.0)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(sends), [0x209, 0x2B9])
    self.assertEqual(self._msg(sends, 0x209),
                     cc.tesla_can.create_longitudinal_209_bridge(CS.das_long_control, None, cc.jerk_limits))
    self.assertEqual(self._msg(sends, 0x2B9), cc.tesla_can.create_longitudinal_bridge(CS.das_control, None))

  def test_209_jerk_limit_clamps_both_profile_fields(self):
    cc = self.controller(True, alpha_long=False, jerk_limit=True, jerk_min=-3.0, jerk_max=3.0)
    CS = make_cs(jerk_t0t1=-12.0, jerk_t1t2=5.52)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)

    addr, dat, bus = self._msg(sends, 0x209)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_longControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    self.assertAlmostEqual(parser.vl["DAS_longControl"]["DAS_velocityProfile_jerkFwd_t0t1"], -3.0)
    self.assertAlmostEqual(parser.vl["DAS_longControl"]["DAS_velocityProfile_jerkFwd_t1t2"], 3.0)

  def test_209_jerk_limit_off_preserves_stock_values(self):
    cc = self.controller(True, alpha_long=False, jerk_limit=False)
    CS = make_cs(jerk_t0t1=-4.2, jerk_t1t2=3.72)
    expected = cc.tesla_can.create_longitudinal_209_bridge(
      CS.das_long_control, None)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._msg(sends, 0x209), expected)

  def test_alpha_long_uses_own_2b9_and_ignores_bridge_long(self):
    for bridge_long in (False, True):
      cc = self.controller(bridge_long, alpha_long=True)
      CS = make_cs(counter=3)
      _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
      self.assertEqual(self._long_addrs(sends), [0x2B9])

      # Stock counter is 3, while the first independent sunnypilot counter is 0.
      _addr, dat, _bus = self._msg(sends, 0x2B9)
      self.assertEqual(dat[6] >> 5, 0)

  def test_stock_passthrough_sends_no_longitudinal_messages(self):
    cc = self.controller(False, alpha_long=False)
    CS = make_cs()
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(sends), [])

  def test_own_2b9_counter_runs_at_25_hz(self):
    cc = self.controller(False)
    CS = make_cs()
    counters = []
    for _ in range(5):
      _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
      for addr, dat, _bus in sends:
        if addr == 0x2B9:
          counters.append(dat[6] >> 5)
    self.assertEqual(counters, [0, 1])

  def test_own_2b9_uses_dynamic_accel_cap(self):
    # The dynamic ceiling applies to Comma 0x2B9 regardless of BridgeLong,
    # including normal and experimental longitudinal planner output.
    for bridge_long in (False, True):
      cc = self.controller(bridge_long, alpha_long=True)
      CS = make_cs(v_ego=0.0)
      _actuators, sends = cc.update(make_cc(accel=2.4, long_active=True), SimpleNamespace(), CS, 0)

      cap = cc._get_fsd_long_chill_accel_max(CS.out.vEgo)
      actual = self._msg(sends, 0x2B9)
      expected = cc.tesla_can.create_longitudinal_command(4, cap, 0, CS.out.vEgo, True)
      self.assertEqual(actual, expected)

  def test_own_2b9_is_inactive_when_longitudinal_inactive(self):
    cc = self.controller(False)
    CS = make_cs()
    _actuators, sends = cc.update(make_cc(accel=1.5, long_active=False), SimpleNamespace(), CS, 0)
    actual = self._msg(sends, 0x2B9)
    expected = cc.tesla_can.create_longitudinal_command(4, 0.0, 0, CS.out.vEgo, False)
    self.assertEqual(actual, expected)

  def test_cruise_disabled_mode_outputs(self):
    CS = make_cs(cruise_enabled=False)

    cc = self.controller(True, alpha_long=False)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(sends), [])

    for bridge_long in (False, True):
      cc = self.controller(bridge_long, alpha_long=True)
      _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
      self.assertEqual(self._long_addrs(sends), [0x2B9])

  def test_skips_209_when_not_stack3(self):
    cc = self.controller(True, alpha_long=False)
    CS = make_cs(long_stack=2)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(sends), [0x2B9])

  def test_does_not_repeat_stock_counters(self):
    cc = self.controller(True, alpha_long=False)
    CS = make_cs()
    _actuators, first_sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    _actuators, second_sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(first_sends), [0x209, 0x2B9])
    self.assertEqual(self._long_addrs(second_sends), [])

  def test_no_replacement_tx_during_aeb(self):
    for bridge_long in (False, True):
      cc = self.controller(bridge_long)
      CS = make_cs(stock_aeb=True)
      _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
      self.assertEqual(self._long_addrs(sends), [])

  def test_no_replacement_tx_during_autopark(self):
    for bridge_long in (False, True):
      cc = self.controller(bridge_long)
      CS = make_cs(autopark=True)
      _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
      self.assertEqual(self._long_addrs(sends), [])

  def test_close_follow_low_speed_skips_dynamic_cap(self):
    from opendbc.car.tesla.values import CarControllerParams
    cc = self.controller(True, alpha_long=True, catch_up=True)
    CS = make_cs(v_ego=8.0)
    curve = cc._get_fsd_long_chill_accel_max(CS.out.vEgo)
    self.assertLess(curve, CarControllerParams.ACCEL_MAX)

    _actuators, sends = cc.update(
      make_cc(accel=2.4, long_active=True), make_cc_sp(True, 20.0), CS, 0)
    actual = self._msg(sends, 0x2B9)
    expected = cc.tesla_can.create_longitudinal_command(4, CarControllerParams.ACCEL_MAX, 0, CS.out.vEgo, True)
    self.assertEqual(actual, expected)
    self.assertNotEqual(actual, cc.tesla_can.create_longitudinal_command(4, curve, 0, CS.out.vEgo, True))

  def test_accel_max_slews_down_after_leaving_unlimit_zone(self):
    from opendbc.car.tesla.values import CarControllerParams
    from opendbc.car import DT_CTRL
    cc = self.controller(True, alpha_long=True, catch_up=True)
    CS = make_cs(v_ego=8.0)
    target = cc._get_fsd_long_chill_accel_max(CS.out.vEgo)
    close = make_cc_sp(True, 20.0)
    far = make_cc_sp(False, 40.0)

    self.assertIsNone(cc._get_accel_max_limit(CS.out.vEgo, close))
    first = cc._get_accel_max_limit(CS.out.vEgo, far)
    self.assertAlmostEqual(first, CarControllerParams.ACCEL_MAX - CarController.ACCEL_MAX_SLEW_DOWN * DT_CTRL)
    self.assertGreater(first, target)

    while cc._accel_max_slew > target + 1e-9:
      cc._get_accel_max_limit(CS.out.vEgo, far)
    self.assertAlmostEqual(cc._accel_max_slew, target)

  def test_catch_up_off_keeps_dynamic_cap_with_close_lead(self):
    cc = self.controller(True, alpha_long=True, catch_up=False)
    CS = make_cs(v_ego=8.0)
    target = cc._get_fsd_long_chill_accel_max(CS.out.vEgo)
    self.assertAlmostEqual(cc._get_accel_max_limit(CS.out.vEgo, make_cc_sp(True, 20.0)), target)

  def _kick_ass_update(self, steer_angle):
    cc = self.controller(True, alpha_long=False, kick_ass=True)
    CS = make_cs(v_ego=25.0, accel_fwd=-0.24, steer_angle=steer_angle, v_cruise=100.0)
    _actuators, _sends = cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(), CS, 0)
    return CS.kickAssActive

  def test_kick_ass_allows_steer_at_limit(self):
    self.assertTrue(self._kick_ass_update(0.0))
    self.assertTrue(self._kick_ass_update(10.0))
    self.assertTrue(self._kick_ass_update(-10.0))

  def test_kick_ass_blocks_steer_beyond_limit(self):
    self.assertFalse(self._kick_ass_update(10.1))
    self.assertFalse(self._kick_ass_update(-10.1))

  def _keep_close_update(self, v_ego=0.0, accel_fwd=0.0, lead_status=True, drel=10.0, accel=0.5, long_active=True,
                         keep_close=True, v_lead=1.0, steer_angle=0.0):
    cc = self.controller(True, alpha_long=False, keep_close=keep_close)
    CS = make_cs(v_ego=v_ego, accel_fwd=accel_fwd, steer_angle=steer_angle)
    _actuators, sends = cc.update(
      make_cc(accel=accel, long_active=long_active), make_cc_sp(lead_status, drel, v_lead), CS, 0)
    return CS.keepCloseActive, sends, CS, cc

  def _209_accel(self, sends):
    addr, dat, bus = self._msg(sends, 0x209)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_longControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    return parser.vl["DAS_longControl"]["DAS_velocityProfile_accelFwd_t0"]

  def test_keep_close_writes_comma_accel_when_active(self):
    active, sends, CS, _cc = self._keep_close_update()
    self.assertTrue(active)
    self.assertAlmostEqual(self._209_accel(sends), CS.comma2B9Accel, delta=0.02)
    self.assertGreater(CS.comma2B9Accel, 0.0)

  def test_keep_close_inactive_without_lead_or_when_stock_accel_nonzero(self):
    active, _, _, _ = self._keep_close_update(lead_status=False)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(accel_fwd=0.12)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(drel=15.0)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(v_ego=2.0)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(long_active=False)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(keep_close=False)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(v_lead=0.0)
    self.assertFalse(active)
    active, _, _, _ = self._keep_close_update(steer_angle=20.1)
    self.assertFalse(active)

  def test_keep_close_stays_on_until_speed_or_stock_or_lead_exit(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=0.0, accel_fwd=0.0)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 10.0, 1.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)

    CS = make_cs(v_ego=2.0, accel_fwd=0.2)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 20.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)

    CS = make_cs(v_ego=3.0, accel_fwd=0.2)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 20.0), CS, 0)
    self.assertFalse(CS.keepCloseActive)

  def test_keep_close_exits_when_stock_accel_reaches_comma(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=0.0, accel_fwd=0.0)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 10.0, 1.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)
    CS = make_cs(v_ego=1.0, accel_fwd=0.6)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseActive)

  def test_keep_close_exits_when_lead_one_gone(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=0.0, accel_fwd=0.0)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 10.0, 1.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)
    CS = make_cs(v_ego=1.0, accel_fwd=0.0)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(False, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseActive)

  def test_keep_close_stop_enters_when_tesla_braking_more(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseActive)
    self.assertTrue(CS.keepCloseStopActive)

  def test_keep_close_stop_does_not_enter_while_start_active(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=0.0, accel_fwd=0.0)
    cc.update(make_cc(accel=0.5, long_active=True), make_cc_sp(True, 10.0, 1.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)
    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0, 1.0), CS, 0)
    self.assertTrue(CS.keepCloseActive)
    self.assertFalse(CS.keepCloseStopActive)

  def test_keep_close_stop_exits_at_low_speed_or_tesla_or_lead(self):
    cc = self.controller(True, alpha_long=False, keep_close=True)
    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertTrue(CS.keepCloseStopActive)

    CS = make_cs(v_ego=0.5, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseStopActive)

    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertTrue(CS.keepCloseStopActive)
    CS = make_cs(v_ego=2.0, accel_fwd=0.0)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseStopActive)

    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertTrue(CS.keepCloseStopActive)
    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(False, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseStopActive)

    CS = make_cs(v_ego=2.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertTrue(CS.keepCloseStopActive)
    CS = make_cs(v_ego=3.0, accel_fwd=-1.2)
    cc.update(make_cc(accel=-0.3, long_active=True), make_cc_sp(True, 10.0), CS, 0)
    self.assertFalse(CS.keepCloseStopActive)

  def _209_speed(self, sends):
    addr, dat, bus = self._msg(sends, 0x209)
    parser = CANParser(self.dbc_names[Bus.party], [("DAS_longControl", 0)], CANBUS.party)
    parser.update((1, [(addr, dat, bus)]))
    return parser.vl["DAS_longControl"]["DAS_velocityProfile_futureTargetSpeedFwd"]

  def _early_brake_update(self, *, lead_status=True, radar=True, v_rel=-1.0, accel_fwd=0.0, accel=-1.0,
                          early_brake=True, long_active=True, v_ego=20.0):
    cc = self.controller(True, alpha_long=False, early_brake=early_brake)
    CS = make_cs(v_ego=v_ego, accel_fwd=accel_fwd)
    _actuators, sends = cc.update(
      make_cc(accel=accel, long_active=long_active),
      make_cc_sp(lead_status=lead_status, lead_drel=20.0, radar=radar, v_rel=v_rel),
      CS, 0)
    return CS.earlyBrakeActive, sends, CS

  def test_early_brake_averages_accel_and_speed_when_active(self):
    active, sends, CS = self._early_brake_update()
    self.assertTrue(active)
    self.assertAlmostEqual(self._209_accel(sends), (0.0 + CS.comma2B9Accel) / 2.0, delta=0.02)
    self.assertAlmostEqual(self._209_speed(sends), (80.0 + CS.comma2B9Speed) / 2.0, delta=0.05)

  def test_early_brake_inactive_without_switch_lead_radar_or_closing(self):
    self.assertFalse(self._early_brake_update(early_brake=False)[0])
    self.assertFalse(self._early_brake_update(lead_status=False)[0])
    self.assertFalse(self._early_brake_update(radar=False)[0])
    self.assertFalse(self._early_brake_update(v_rel=0.0)[0])
    self.assertFalse(self._early_brake_update(v_rel=1.0)[0])
    self.assertFalse(self._early_brake_update(accel_fwd=-1.0, accel=-0.5)[0])
    self.assertFalse(self._early_brake_update(v_ego=20.0 / 3.6)[0])
    self.assertFalse(self._early_brake_update(v_ego=5.0)[0])


if __name__ == "__main__":
  unittest.main()
