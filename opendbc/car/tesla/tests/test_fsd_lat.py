import unittest
from types import SimpleNamespace

from opendbc.car import Bus, structs
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import DBC
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


class Actuators:
  def __init__(self, steer_angle=3.0):
    self.steeringAngleDeg = steer_angle
    self.accel = 0.0

  def as_builder(self):
    return self


def make_cs(angle_request=10.0, control_type=2, haptic=1, ap_state=3, v_ego=20.0):
  out = structs.CarState()
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.steeringAngleDeg = 0.0
  out.steeringTorque = 0.0
  return SimpleNamespace(
    out=out,
    out_sp=structs.CarStateSP(),
    hands_on_level=0,
    stock_ap_lateral_active=ap_state not in (0, 1, 2) and control_type != 0,
    das_steering_control={
      "DAS_steeringAngleRequest": angle_request,
      "DAS_steeringControlType": control_type,
      "DAS_steeringHapticRequest": haptic,
    },
    das_control={"DAS_controlCounter": 0},
  )


def make_cc(lat_active=True, steer_angle=3.0):
  return SimpleNamespace(
    enabled=lat_active,
    latActive=lat_active,
    actuators=Actuators(steer_angle),
    cruiseControl=SimpleNamespace(cancel=False),
    longActive=False,
  )


class TestFsdLatBridge(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.dbc_names = {Bus.party: DBC[self.CP.carFingerprint][Bus.party]}

  def controller(self, bridge=False, mix=False, long_chill=False):
    CP_SP = structs.CarParamsSP()
    if bridge:
      CP_SP.flags |= int(TeslaFlagsSP.FSD_BRIDGE_LAT)
    if mix:
      CP_SP.flags |= int(TeslaFlagsSP.COOP_STEERING)
    if long_chill:
      CP_SP.flags |= int(TeslaFlagsSP.FSD_LONG_CHILL)
    cc = CarController(self.dbc_names, self.CP, CP_SP)
    cc._params = None
    cc.update_params(None)
    return cc

  def test_bridge_uses_negated_fsd_angle(self):
    cc = self.controller(bridge=True)
    CS = make_cs(angle_request=12.0, control_type=2)
    actuators, sends = cc.update(make_cc(steer_angle=1.0), SimpleNamespace(), CS, 0)
    self.assertTrue(sends)
    self.assertTrue(cc.fsd_bridge_active)
    self.assertLess(actuators.steeringAngleDeg, 0)

  def test_final_output_is_limited_after_bridge_and_mixing(self):
    cc = self.controller(bridge=True)
    CS = make_cs(angle_request=365.35, control_type=1)
    actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)

    self.assertEqual(actuators.steeringAngleDeg, -359.0)
    self.assertEqual(sends[0][0], 0x488)
    self.assertEqual(self._steer_type(sends), 1)

  def test_final_output_limit_preserves_steering_sign(self):
    cc = self.controller(bridge=True)
    CS = make_cs(angle_request=-365.35, control_type=1)
    actuators, sends = cc.update(make_cc(), SimpleNamespace(), CS, 0)

    self.assertEqual(actuators.steeringAngleDeg, 359.0)
    self.assertEqual(sends[0][0], 0x488)
    self.assertEqual(self._steer_type(sends), 1)

  def test_no_bridge_uses_comma_angle(self):
    cc = self.controller(bridge=False)
    CS = make_cs(angle_request=12.0)
    actuators, _ = cc.update(make_cc(steer_angle=4.0), SimpleNamespace(), CS, 0)
    self.assertFalse(cc.fsd_bridge_active)
    self.assertGreater(actuators.steeringAngleDeg, 0)

  def test_bridge_type_zero_stays_none(self):
    cc = self.controller(bridge=True)
    CS = make_cs(angle_request=12.0, control_type=0, ap_state=0)
    actuators, sends = cc.update(make_cc(lat_active=True, steer_angle=4.0), SimpleNamespace(), CS, 0)
    self.assertTrue(cc.fsd_bridge_active)
    self.assertEqual(sends[0][0], 0x488)
    self.assertEqual(sends[0][1][2] >> 6, 0)


  def _steer_type(self, sends):
    addr, dat, _bus = sends[0]
    self.assertEqual(addr, 0x488)
    return dat[2] >> 5

  def test_bridge_keeps_stock_type_when_lat_inactive(self):
    cc = self.controller(bridge=True)
    CS = make_cs(angle_request=12.0, control_type=1, ap_state=8)
    _, sends = cc.update(make_cc(lat_active=False, steer_angle=4.0), SimpleNamespace(), CS, 0)
    self.assertTrue(cc.fsd_bridge_active)
    self.assertEqual(self._steer_type(sends), 1)

  def test_no_bridge_lat_inactive_sends_none(self):
    cc = self.controller(bridge=False)
    CS = make_cs(angle_request=12.0, control_type=1, ap_state=6)
    _, sends = cc.update(make_cc(lat_active=False), SimpleNamespace(), CS, 0)
    self.assertFalse(cc.fsd_bridge_active)
    self.assertEqual(self._steer_type(sends), 0)


if __name__ == "__main__":
  unittest.main()
