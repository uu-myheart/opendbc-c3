import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CANBUS, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

try:
  from openpilot.common.params import Params
except ImportError:
  Params = None


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.apply_angle_last = 0
    self.apply_angle_mixed = 0
    self.coop_steer = CoopSteeringCarController()
    self.fsd_bridge_active = False
    self.das_body_controls_counter_last = None
    self.das_control_counter_last = None
    self.das_long_control_counter_last = None
    self.packer = CANPacker(dbc_names[Bus.party])
    vehicle_packer = CANPacker("tesla_modely_das_bodycontrols")
    self.tesla_can = TeslaCAN(CP, self.packer, vehicle_packer)
    self._params = Params() if Params is not None else None

    # Dynamic accel curve packed into CP_SP.flags (same encoding as openpilot).
    accel_start_units = (self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_ACCEL_START_MASK.value) >> 8
    accel_end_units = (self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_ACCEL_END_MASK.value) >> 15
    speed_start_units = (self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_SPEED_START_MASK.value) >> 22
    speed_end_units = (self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL_DYNAMIC_SPEED_END_MASK.value) >> 27
    self.fsd_long_chill_accel_start = accel_start_units * 0.04 if accel_start_units else 1.68
    self.fsd_long_chill_accel_end = accel_end_units * 0.04 if accel_end_units else 0.68
    self.fsd_long_chill_speed_start = speed_start_units * 5.0
    self.fsd_long_chill_speed_end = max(speed_end_units * 5.0, self.fsd_long_chill_speed_start + 5.0)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def _bridge_lat_on(self):
    if self._params is not None:
      return bool(self._params.get_bool("TeslaFsdBridgeLat"))
    return bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT)

  def _bridge_long_on(self):
    if self._params is not None:
      return bool(self._params.get_bool("TeslaFsdLongChill"))
    return bool(self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL)

  def _alpha_long_on(self):
    if self._params is not None:
      return bool(self._params.get_bool("AlphaLongitudinalEnabled"))
    return bool(self.CP.openpilotLongitudinalControl)

  def _get_fsd_long_chill_accel_max(self, v_ego):
    speed_kph = v_ego * 3.6
    accel_max = np.interp(
      speed_kph,
      [self.fsd_long_chill_speed_start, self.fsd_long_chill_speed_end],
      [self.fsd_long_chill_accel_start, self.fsd_long_chill_accel_end],
    )
    return np.floor((accel_max + 1e-9) / 0.04) * 0.04

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    cancel_enabled = bool(self._params.get_bool("CancelFsdAutoTurnSignal")) if self._params is not None else False
    das_body = getattr(CS, "das_body_controls", None)
    if cancel_enabled and getattr(CS, "autopilot_state", 0) == 6 and das_body is not None:
      turn_request = int(das_body["DAS_turnIndicatorRequest"])
      body_counter = int(das_body["DAS_bodyControlsCounter"])
      if turn_request in (1, 2) and body_counter != self.das_body_controls_counter_last:
        self.das_body_controls_counter_last = body_counter
        can_sends.append(self.tesla_can.create_cancel_turn_indicator_request(das_body, CANBUS.vehicle))
    else:
      self.das_body_controls_counter_last = None

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    # When enabling in a tight curve, we wait until user reduces steering force to start steering.
    # Canceling is done on rising edge and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.frame % CarControllerParams.STEER_STEP == 0:
      fsd_bridge_active = self._bridge_lat_on()
      if fsd_bridge_active:
        # Tesla CAN steering angles use the opposite sign from openpilot's convention.
        stock = CS.das_steering_control
        desired_angle = -float(stock["DAS_steeringAngleRequest"])
      else:
        desired_angle = actuators.steeringAngleDeg

      self.apply_angle_last = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
      apply_angle, steer_enabled = self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)
      self.apply_angle_mixed = apply_angle

      if fsd_bridge_active:
        can_sends.append(self.tesla_can.create_steering_control(
          apply_angle,
          True,
          control_type=int(stock["DAS_steeringControlType"]),
          haptic_request=stock["DAS_steeringHapticRequest"],
        ))
      else:
        can_sends.append(self.tesla_can.create_steering_control(apply_angle, steer_enabled))
      self.fsd_bridge_active = fsd_bridge_active

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    stock_aeb = CS.out.stockAeb
    autopark = getattr(CS, "autopark", False)
    alpha_long = self._alpha_long_on()
    bridge_long = self._bridge_long_on()
    bridge_stock_long = bridge_long and not alpha_long
    cap = self._get_fsd_long_chill_accel_max(CS.out.vEgo)

    # Bridge Long processes stock stack 3 DAS_longControl only while stock
    # longitudinal is selected and cruise is active.
    das_long = getattr(CS, "das_long_control", None)
    if bridge_stock_long and CS.out.cruiseState.enabled and not autopark and not stock_aeb and das_long is not None:
      long_stack = int(das_long["DAS_longControlStack"])
      long_counter = int(das_long["DAS_longControlCounter"])
      if long_stack == 3 and long_counter != self.das_long_control_counter_last:
        can_sends.append(self.tesla_can.create_longitudinal_209_bridge(das_long, cap))
        self.das_long_control_counter_last = long_counter
      elif long_stack != 3:
        self.das_long_control_counter_last = None
    else:
      self.das_long_control_counter_last = None

    # Alpha Long always wins and sends sunnypilot 0x2B9. Otherwise Bridge Long
    # processes stock 0x2B9 only while cruise is active. With both off, stock
    # longitudinal passes through untouched and sunnypilot sends nothing.
    if alpha_long:
      self.das_control_counter_last = None
      if not autopark and not stock_aeb and self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        # Apply the same speed-dependent acceleration ceiling to sunnypilot's
        # own 0x2B9 output in both normal and experimental longitudinal modes.
        accel_max = min(CarControllerParams.ACCEL_MAX, cap)
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max)) if CC.longActive else 0.0
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))
    elif bridge_stock_long and CS.out.cruiseState.enabled:
      if not autopark and not stock_aeb:
        stock_counter = int(CS.das_control["DAS_controlCounter"])
        if stock_counter != self.das_control_counter_last:
          can_sends.append(self.tesla_can.create_longitudinal_bridge(CS.das_control, cap))
          self.das_control_counter_last = stock_counter
      else:
        self.das_control_counter_last = None
    else:
      self.das_control_counter_last = None

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_mixed

    self.frame += 1
    return new_actuators, can_sends
