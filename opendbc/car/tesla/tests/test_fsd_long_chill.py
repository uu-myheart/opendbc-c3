import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import DBC
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


class Actuators:
  def __init__(self, steer_angle=0.0, accel=0.0):
    self.steeringAngleDeg = steer_angle
    self.accel = accel

  def as_builder(self):
    return self


def make_cs(v_ego=20.0, cruise_enabled=True, stock_aeb=False, acc_max=2.0, acc_min=-1.0,
            counter=3, long_stack=3, long_counter=2, accel_fwd=1.5):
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
      "DAS_velocityProfile_jerkFwd_t0t1": 0.0,
      "DAS_velocityProfile_futureTargetSpeedFwd": 80.0,
      "DAS_velocityProfile_jerkFwd_t1t2": 0.0,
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
  )


def make_cc():
  return SimpleNamespace(
    latActive=False,
    actuators=Actuators(),
    cruiseControl=SimpleNamespace(cancel=False),
    longActive=False,
  )


class TestFsdLongChill(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}

  def controller(self, long_chill=True):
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
    cc._params = None
    return cc

  def test_caps_2b9_and_209_when_cruise_enabled(self):
    cc = self.controller(True)
    CS = make_cs(acc_max=2.4, accel_fwd=2.4, v_ego=0.0)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    addrs = [s[0] for s in sends]
    self.assertIn(0x2B9, addrs)
    self.assertIn(0x209, addrs)

  def test_no_long_when_switch_off(self):
    cc = self.controller(False)
    CS = make_cs()
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    addrs = [s[0] for s in sends if s[0] in (0x2B9, 0x209)]
    self.assertEqual(addrs, [])

  def test_skips_209_when_not_stack3(self):
    cc = self.controller(True)
    CS = make_cs(long_stack=2)
    _actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)
    addrs = [s[0] for s in sends]
    self.assertIn(0x2B9, addrs)
    self.assertNotIn(0x209, addrs)


if __name__ == "__main__":
  unittest.main()
