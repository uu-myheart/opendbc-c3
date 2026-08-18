import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.structs import CarParams
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CANBUS


class TestCancelTurnIndicator(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("tesla_modely_das_bodycontrols")
    self.parser = CANParser("tesla_modely_das_bodycontrols", [("DAS_bodyControls", 10)], CANBUS.vehicle)
    self.tesla_can = TeslaCAN(CarParams(), CANPacker("tesla_model3_party"), self.packer)

  def test_cancels_stock_turn_request_and_advances_counter(self):
    stock = {
      "DAS_headlightRequest": 2,
      "DAS_wiperSpeed": 3,
      "DAS_turnIndicatorRequest": 1,
      "DAS_turnIndicatorRequestReason": 9,
      "DAS_bodyControlsCounter": 15,
    }
    msg = self.tesla_can.create_cancel_turn_indicator_request(stock)
    self.parser.update([int(1e9), [msg]])

    values = self.parser.vl["DAS_bodyControls"]
    self.assertEqual(values["DAS_turnIndicatorRequest"], 3)
    self.assertEqual(values["DAS_turnIndicatorRequestReason"], 9)
    self.assertEqual(values["DAS_bodyControlsCounter"], 0)
    self.assertEqual(values["DAS_headlightRequest"], 2)
    self.assertEqual(values["DAS_wiperSpeed"], 3)

  def test_request_layout_is_three_bits(self):
    stock = {
      "DAS_turnIndicatorRequest": 4,  # DEFER needs the 3rd bit
      "DAS_bodyControlsCounter": 1,
    }
    packed = self.packer.make_can_msg("DAS_bodyControls", CANBUS.vehicle, stock)
    self.parser.update([int(1e9), [packed]])
    self.assertEqual(self.parser.vl["DAS_bodyControls"]["DAS_turnIndicatorRequest"], 4)


if __name__ == "__main__":
  unittest.main()
