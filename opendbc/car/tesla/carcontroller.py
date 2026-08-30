import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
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


class TeslaSettings:
  def __init__(self, bridge_lat: bool, bridge_long: bool, alpha_long: bool, kick_ass: bool):
    self.bridge_lat = bridge_lat
    self.bridge_long = bridge_long
    self.alpha_long = alpha_long
    self.kick_ass = kick_ass


class CarController(CarControllerBase):
  JERK_SIGNAL_MIN = -15.36
  JERK_SIGNAL_MAX = 15.24
  JERK_LIMIT_DEFAULT_MIN = -3.0
  JERK_LIMIT_DEFAULT_MAX = 3.0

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
    self.settings = TeslaSettings(False, False, False, False)
    self.update_params(self._params)
    self.jerk_limits = self._load_209_jerk_limits()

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

  def update_params(self, params) -> None:
    if params is None:
      settings = TeslaSettings(
        bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT),
        bool(self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL),
        bool(self.CP.openpilotLongitudinalControl),
        False,
      )
    else:
      settings = TeslaSettings(
        bool(params.get_bool("TeslaFsdBridgeLat")),
        bool(params.get_bool("TeslaFsdLongChill")),
        bool(params.get_bool("AlphaLongitudinalEnabled")),
        bool(params.get_bool("TeslaKickAss")),
      )
    self.settings = settings

  def _load_209_jerk_limits(self):
    if self._params is None or not self._params.get_bool("TeslaFsdJerkLimit"):
      return None

    try:
      jerk_min = float(self._params.get("TeslaFsdJerkMin"))
    except (TypeError, ValueError):
      jerk_min = self.JERK_LIMIT_DEFAULT_MIN
    try:
      jerk_max = float(self._params.get("TeslaFsdJerkMax"))
    except (TypeError, ValueError):
      jerk_max = self.JERK_LIMIT_DEFAULT_MAX

    jerk_min = float(np.clip(jerk_min, self.JERK_SIGNAL_MIN, 0.0))
    jerk_max = float(np.clip(jerk_max, 0.0, self.JERK_SIGNAL_MAX))
    return jerk_min, jerk_max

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
    settings = self.settings

    cancel_enabled = bool(getattr(CC_SP, "cancelFsdAutoTurnSignal", False))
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
      fsd_bridge_active = settings.bridge_lat
      if fsd_bridge_active:
        # Tesla CAN steering angles use the opposite sign from openpilot's convention.
        stock = CS.das_steering_control
        apply_angle = -float(stock["DAS_steeringAngleRequest"])
      else:
        desired_angle = actuators.steeringAngleDeg
        self.apply_angle_last = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                            CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
        apply_angle = self.apply_angle_last

      apply_angle, steer_enabled = self.coop_steer.update(
        apply_angle, lat_active, self.CP_SP, CS, self.VM, apply_limits=not fsd_bridge_active)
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
    alpha_long = settings.alpha_long
    bridge_long = settings.bridge_long
    bridge_stock_long = bridge_long and not alpha_long
    cap = self._get_fsd_long_chill_accel_max(CS.out.vEgo)

    accel_max = min(CarControllerParams.ACCEL_MAX, cap)
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max)) if CC.longActive else 0.0
    CS.comma2B9Accel = accel
    CS.comma2B9Speed = min(max(CS.out.vEgo + accel, 0.0) * CV.MS_TO_KPH, 400.0)

    # Bridge Long processes stock stack 3 DAS_longControl only while stock
    # longitudinal is selected and cruise is active.
    das_long = getattr(CS, "das_long_control", None)
    kick_ass_active = False
    if bridge_stock_long and CS.out.cruiseState.enabled and not autopark and not stock_aeb and das_long is not None:
      cruise_speed = CS.out.vCruise
      current_speed = CS.out.vEgo * CV.MS_TO_KPH
      stock_accel = float(das_long["DAS_velocityProfile_accelFwd_t0"])
      kick_ass_active = (settings.kick_ass and not CC_SP.kickAssNavigationBlocked and
                         not CC_SP.leadOne.status and cruise_speed >= 80.0 and
                         cruise_speed - 20.0 < current_speed < cruise_speed and
                         -0.8 < stock_accel <= 0.0 and CS.comma2B9Accel > stock_accel and CS.comma2B9Accel > 0.0)

      long_counter = int(das_long["DAS_longControlCounter"])
      if long_counter != self.das_long_control_counter_last:
        das_long_to_send = dict(das_long)
        if kick_ass_active:
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = min(stock_accel + 0.096, CS.comma2B9Accel)
        can_sends.append(self.tesla_can.create_longitudinal_209_bridge(das_long_to_send, cap, self.jerk_limits))
        self.das_long_control_counter_last = long_counter
    else:
      self.das_long_control_counter_last = None
    CS.kickAssActive = kick_ass_active

    # Alpha Long always wins and sends sunnypilot 0x2B9. Otherwise Bridge Long
    # processes stock 0x2B9 only while cruise is active. With both off, stock
    # longitudinal passes through untouched and sunnypilot sends nothing.
    if alpha_long:
      self.das_control_counter_last = None
      if not autopark and not stock_aeb and self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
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
