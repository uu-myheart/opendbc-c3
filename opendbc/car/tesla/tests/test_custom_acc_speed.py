#!/usr/bin/env python3
import unittest

from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.teslacan import TeslaCAN


class TestCustomAccSpeed(unittest.TestCase):
  def test_replaces_only_speed_and_checksum(self):
    stock = bytes.fromhex("650200e00080df32")
    tesla_can = object.__new__(TeslaCAN)

    address, dat, bus = tesla_can.create_custom_acc_speed(stock, 19)

    self.assertEqual(address, 0x389)
    self.assertEqual(bus, 0)
    self.assertEqual(dat, bytes.fromhex("1e0200e00080dfeb"))
    self.assertEqual(dat[1:7], stock[1:7])

  def test_reference_speed_tracks_until_assisted_driving_enabled(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = None

    controller._update_custom_acc_reference_speed(0.0, 0.0, False, 5)
    self.assertEqual(controller.custom_acc_speed_kph, 5)

    controller._update_custom_acc_reference_speed(10.0, 50.0 / 3.6, False, 5)
    self.assertEqual(controller.custom_acc_speed_kph, 50)

    controller._update_custom_acc_reference_speed(20.0, 50.0 / 3.6, False, 5)
    self.assertEqual(controller.custom_acc_speed_kph, 72)

    controller._update_custom_acc_reference_speed(50.0, 0.0, False, 5)
    self.assertEqual(controller.custom_acc_speed_kph, 140)

    controller._update_custom_acc_reference_speed(10.0, 30.0 / 3.6, True, 5)
    self.assertEqual(controller.custom_acc_speed_kph, 140)

  def test_reference_speed_uses_custom_minimum(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = None

    controller._update_custom_acc_reference_speed(10.0, 30.0 / 3.6, False, 60)
    self.assertEqual(controller.custom_acc_speed_kph, 60)

    controller._update_custom_acc_reference_speed(20.0, 0.0, False, 60)
    self.assertEqual(controller.custom_acc_speed_kph, 72)

  def test_amap_camera_speed_limit_has_priority_over_can_limit(self):
    can_limit_ms = 100.0 / 3.6

    selected = CarController._select_custom_acc_speed_limit(can_limit_ms, True, 80)
    self.assertAlmostEqual(selected, 80.0 / 3.6)

    selected = CarController._select_custom_acc_speed_limit(can_limit_ms, False, 80)
    self.assertAlmostEqual(selected, can_limit_ms)

  def test_auto_speed_increase_uses_map_speed_rising_edge(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = 40
    controller._custom_acc_auto_speed_increase_previous_map_kph = None

    controller._process_custom_acc_auto_speed_increase(40.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 40)

    controller._process_custom_acc_auto_speed_increase(60.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 60)

    controller._process_custom_acc_auto_speed_increase(50.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 60)

  def test_auto_speed_increase_does_not_override_manual_scroll_without_new_rise(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = 40
    controller._custom_acc_auto_speed_increase_previous_map_kph = 60

    controller._process_custom_acc_auto_speed_increase(60.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 40)

  def test_auto_speed_increase_tracks_baseline_while_inactive_and_resets_on_invalid_limit(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = 40
    controller._custom_acc_auto_speed_increase_previous_map_kph = 40

    controller._process_custom_acc_auto_speed_increase(60.0 / 3.6, False)
    self.assertEqual(controller.custom_acc_speed_kph, 40)
    self.assertEqual(controller._custom_acc_auto_speed_increase_previous_map_kph, 60)

    controller._process_custom_acc_auto_speed_increase(80.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 80)

    controller._process_custom_acc_auto_speed_increase(0.0, True)
    self.assertIsNone(controller._custom_acc_auto_speed_increase_previous_map_kph)

    controller.custom_acc_speed_kph = 50
    controller._process_custom_acc_auto_speed_increase(100.0 / 3.6, True)
    self.assertEqual(controller.custom_acc_speed_kph, 50)

  @staticmethod
  def _auto_speed_decrease_controller(target_kph=90):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = target_kph
    controller._custom_acc_auto_speed_decrease_visible = False
    controller._custom_acc_auto_speed_decrease_active = False
    controller._custom_acc_auto_speed_decrease_target_kph = 0
    controller._custom_acc_auto_speed_decrease_step_count = 0
    controller._custom_acc_auto_speed_decrease_start_distance_m = 0
    return controller

  def test_auto_speed_decrease_waits_for_start_distance_then_uses_100_cycles(self):
    controller = self._auto_speed_decrease_controller()

    controller._process_custom_acc_auto_speed_decrease(True, 70, 700, 200, True)
    self.assertTrue(controller._custom_acc_auto_speed_decrease_visible)
    self.assertFalse(controller._custom_acc_auto_speed_decrease_active)
    self.assertEqual(controller._custom_acc_auto_speed_decrease_start_distance_m, 644)

    controller._process_custom_acc_auto_speed_decrease(True, 70, 644, 200, True)
    self.assertTrue(controller._custom_acc_auto_speed_decrease_active)
    self.assertEqual(controller._custom_acc_auto_speed_decrease_target_kph, 70)

    for _ in range(99):
      controller._process_custom_acc_auto_speed_decrease(True, 70, 600, 200, True)
    self.assertEqual(controller.custom_acc_speed_kph, 90)

    controller._process_custom_acc_auto_speed_decrease(True, 70, 600, 200, True)
    self.assertEqual(controller.custom_acc_speed_kph, 89)

  def test_auto_speed_decrease_uses_saved_target_while_active(self):
    controller = self._auto_speed_decrease_controller(target_kph=71)
    controller._process_custom_acc_auto_speed_decrease(True, 70, 0, 200, True)
    self.assertTrue(controller._custom_acc_auto_speed_decrease_active)

    for _ in range(100):
      controller._process_custom_acc_auto_speed_decrease(True, 40, 0, 200, True)

    self.assertEqual(controller.custom_acc_speed_kph, 70)
    self.assertFalse(controller._custom_acc_auto_speed_decrease_active)
    self.assertFalse(controller._custom_acc_auto_speed_decrease_visible)

  def test_auto_speed_decrease_requires_enabled_valid_camera_and_higher_target(self):
    cases = [
      (False, 70, 100, 200, True),
      (True, 70, 100, 200, False),
      (True, 90, 100, 200, True),
    ]
    for camera_valid, limit_kph, distance_m, margin_m, enabled in cases:
      with self.subTest(camera_valid=camera_valid, limit_kph=limit_kph, enabled=enabled):
        controller = self._auto_speed_decrease_controller()
        controller._process_custom_acc_auto_speed_decrease(
          camera_valid, limit_kph, distance_m, margin_m, enabled
        )
        self.assertFalse(controller._custom_acc_auto_speed_decrease_visible)
        self.assertFalse(controller._custom_acc_auto_speed_decrease_active)

  def test_auto_speed_decrease_exits_when_camera_becomes_invalid(self):
    controller = self._auto_speed_decrease_controller()
    controller._process_custom_acc_auto_speed_decrease(True, 70, 0, 200, True)
    self.assertTrue(controller._custom_acc_auto_speed_decrease_active)

    controller._process_custom_acc_auto_speed_decrease(False, 0, 0, 200, True)
    self.assertFalse(controller._custom_acc_auto_speed_decrease_active)
    self.assertEqual(controller._custom_acc_auto_speed_decrease_start_distance_m, 0)

  def test_scroll_gestures_and_limits(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = 19
    controller._custom_acc_scroll_active = False
    controller._custom_acc_scroll_total = 0
    controller._custom_acc_scroll_fast = False

    controller._process_custom_acc_scroll_events([1, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 20)

    controller._process_custom_acc_scroll_events([-1, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 19)

    controller._process_custom_acc_scroll_events([1, 5, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 24)

    controller._process_custom_acc_scroll_events([-4, -4, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 19)

    controller._process_custom_acc_scroll_events([-1, 1, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 19)

    controller.custom_acc_speed_kph = 139
    controller._process_custom_acc_scroll_events([7, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 140)

    controller.custom_acc_speed_kph = 6
    controller._process_custom_acc_scroll_events([-7, 0], True)
    self.assertEqual(controller.custom_acc_speed_kph, 5)

  def test_rp2040_scroll_deltas_and_limits(self):
    controller = object.__new__(CarController)
    controller.custom_acc_speed_kph = 50

    controller._process_rp2040_scroll_deltas([1, 5], False)
    self.assertEqual(controller.custom_acc_speed_kph, 50)

    controller._process_rp2040_scroll_deltas([1, 5, -1], True)
    self.assertEqual(controller.custom_acc_speed_kph, 55)

    controller.custom_acc_speed_kph = 139
    controller._process_rp2040_scroll_deltas([5], True)
    self.assertEqual(controller.custom_acc_speed_kph, 140)

    controller.custom_acc_speed_kph = 6
    controller._process_rp2040_scroll_deltas([-5], True)
    self.assertEqual(controller.custom_acc_speed_kph, 5)


if __name__ == "__main__":
  unittest.main()
