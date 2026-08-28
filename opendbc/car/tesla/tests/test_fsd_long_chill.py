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
            jerk_t0t1=0.0, jerk_t1t2=0.0, autopark=False):
  out = structs.CarState()
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.steeringAngleDeg = 0.0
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
    das_long_control={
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


class TestFsdLongChill(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}

  def controller(self, long_chill=True, alpha_long=True, jerk_limit=False, jerk_min=-3.0, jerk_max=3.0):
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

  def test_bridge_caps_2b9_and_209(self):
    cc = self.controller(True, alpha_long=False)
    CS = make_cs(acc_max=2.4, accel_fwd=2.4, v_ego=0.0)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    self.assertEqual(self._long_addrs(sends), [0x209, 0x2B9])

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
      CS.das_long_control, cc._get_fsd_long_chill_accel_max(CS.out.vEgo))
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


if __name__ == "__main__":
  unittest.main()
