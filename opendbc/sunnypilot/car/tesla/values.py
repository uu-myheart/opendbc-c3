"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import IntFlag


class TeslaFlagsSP(IntFlag):
  HAS_VEHICLE_BUS = 1  # Multi-finger infotainment press signal is present on the VEHICLE bus with the deprecated Tesla harness installed
  COOP_STEERING = 2  # virtual torque blending
  MADS_SCREEN_BUTTON_3_FINGER = 4
  MADS_SCREEN_BUTTON_4_FINGER = 8
  MADS_SCREEN_BUTTON_5_FINGER = 16
  FSD_BRIDGE_LAT = 32  # FSD lateral CAN bridge
  FSD_LONG_CHILL = 64
  FSD_LONG_CHILL_DYNAMIC = 128
  FSD_LONG_CHILL_DYNAMIC_ACCEL_START_MASK = 0x7F << 8
  FSD_LONG_CHILL_DYNAMIC_ACCEL_END_MASK = 0x7F << 15
  FSD_LONG_CHILL_DYNAMIC_SPEED_START_MASK = 0x1F << 22
  FSD_LONG_CHILL_DYNAMIC_SPEED_END_MASK = 0x1F << 27


class MadsScreenButtonType:
  OFF = 0
  THREE_FINGER = 1
  FOUR_FINGER = 2
  FIVE_FINGER = 3


class TeslaSafetyFlagsSP:
  HAS_VEHICLE_BUS = 1
  MADS_SCREEN_BUTTON_3_FINGER = 2
  MADS_SCREEN_BUTTON_4_FINGER = 4
  MADS_SCREEN_BUTTON_5_FINGER = 8
