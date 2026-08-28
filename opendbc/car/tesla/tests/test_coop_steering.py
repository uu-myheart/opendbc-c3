import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import (
  STEER_OVERRIDE_DELTA_GAIN_LIMIT_CENTERING,
  STEER_OVERRIDE_MIN_TORQUE,
  STEER_OVERRIDE_TORQUE_RANGE,
  CoopSteeringCarController,
)
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


def make_cs(torque=0.0, v_ego=20.0, steer_angle=0.0):
  out = structs.CarState()
  out.steeringTorque = torque
  out.vEgo = v_ego
  out.vEgoRaw = v_ego
  out.steeringAngleDeg = steer_angle
  return SimpleNamespace(out=out)


def make_cp_sp(enabled):
  CP_SP = structs.CarParamsSP()
  CP_SP.flags = int(TeslaFlagsSP.COOP_STEERING) if enabled else 0
  return CP_SP


class TestCoopSteering(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params("TESLA_MODEL_Y")
    self.VM = VehicleModel(CP)
    self.controller = CoopSteeringCarController()

  def step(self, apply_angle, torque, enabled=True, lat_active=True, v_ego=20.0, apply_limits=True):
    return self.controller.update(apply_angle, lat_active, make_cp_sp(enabled),
                                  make_cs(torque=torque, v_ego=v_ego), self.VM, apply_limits=apply_limits)

  def test_centering_gain_matches_openpilot_time_rate(self):
    self.assertEqual(STEER_OVERRIDE_DELTA_GAIN_LIMIT_CENTERING,
                     5.0 / 0.01 / STEER_OVERRIDE_TORQUE_RANGE)

  def test_disabled_passes_through_desired_angle(self):
    # Prime the resume limiter while inactive so the first active frame is not ramped.
    self.step(8.0, torque=2.0, enabled=False, lat_active=False)
    out = self.step(8.0, torque=2.0, enabled=False, lat_active=True)
    self.assertEqual(out.steeringAngleDeg, 8.0)
    self.assertEqual(self.controller.angle_override, 0)

  def test_inactive_resets_override(self):
    self.step(0.0, torque=2.0, enabled=True, lat_active=True)
    self.assertNotEqual(self.controller.angle_override, 0)
    out = self.step(3.0, torque=2.0, enabled=True, lat_active=False)
    self.assertEqual(out.steeringAngleDeg, 3.0)
    self.assertEqual(self.controller.angle_override, 0)

  def test_deadzone_does_not_build_override(self):
    for _ in range(50):
      self.step(0.0, torque=STEER_OVERRIDE_MIN_TORQUE)
    self.assertLess(abs(self.controller.angle_override), 1e-6)

  def test_driver_torque_builds_override_in_same_direction(self):
    last = 0.0
    grew = False
    for _ in range(40):
      self.step(0.0, torque=2.0)
      if abs(self.controller.angle_override) > abs(last) + 1e-6:
        grew = True
      last = self.controller.angle_override
    self.assertTrue(grew)
    self.assertGreater(self.controller.angle_override, 0.5)

  def test_opposite_torque_is_negative_override(self):
    for _ in range(40):
      self.step(0.0, torque=-2.0)
    self.assertLess(self.controller.angle_override, -0.5)

  def test_release_centers_override(self):
    for _ in range(40):
      self.step(0.0, torque=2.0)
    peaked = self.controller.angle_override
    self.assertGreater(peaked, 0.5)
    for _ in range(80):
      self.step(0.0, torque=0.0)
    self.assertLess(abs(self.controller.angle_override), peaked * 0.25)

  def test_same_direction_upstream_delta_is_deducted(self):
    for _ in range(10):
      self.step(0.0, torque=2.0)
    override_before = self.controller.angle_override

    self.step(4.0, torque=2.0)
    self.assertLess(self.controller.angle_override - override_before, 4.0)

  def test_limit_bypass_preserves_desired_angle(self):
    out = self.step(20.0, torque=0.0, enabled=False, apply_limits=False)
    self.assertEqual(out.steeringAngleDeg, 20.0)

  def test_output_includes_override_when_enabled(self):
    out = None
    for _ in range(30):
      out = self.step(0.0, torque=2.0)
    self.assertIsNotNone(out)
    self.assertTrue(out.lat_active)
    self.assertGreater(abs(out.steeringAngleDeg), 0.2)


if __name__ == "__main__":
  unittest.main()
