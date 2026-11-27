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


if __name__ == "__main__":
  unittest.main()
