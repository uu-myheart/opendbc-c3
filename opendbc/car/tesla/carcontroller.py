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
    self.packer = CANPacker(dbc_names[Bus.party])
    vehicle_packer = CANPacker("tesla_modely_das_bodycontrols")
    self.tesla_can = TeslaCAN(CP, self.packer, vehicle_packer)
    self._params = Params() if Params is not None else None

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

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
      fsd_bridge_enabled = bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT)
      fsd_bridge_active = bool(fsd_bridge_enabled and getattr(CS, "stock_ap_lateral_active", False) and
                               getattr(CS, "das_steering_control", None) is not None)
      if fsd_bridge_active:
        # Tesla CAN steering angles use the opposite sign from openpilot's convention.
        desired_angle = -float(CS.das_steering_control["DAS_steeringAngleRequest"])
      else:
        desired_angle = actuators.steeringAngleDeg

      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)

      apply_angle, steer_enabled = self.coop_steer.update(self.apply_angle_last, lat_active, self.CP_SP, CS, self.VM)
      self.apply_angle_mixed = apply_angle
      if fsd_bridge_active:
        can_sends.append(self.tesla_can.create_steering_control(
          apply_angle,
          steer_enabled,
          control_type=CS.das_steering_control["DAS_steeringControlType"],
          haptic_request=CS.das_steering_control["DAS_steeringHapticRequest"],
        ))
      else:
        can_sends.append(self.tesla_can.create_steering_control(apply_angle, steer_enabled))
      self.fsd_bridge_active = fsd_bridge_active

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_mixed

    self.frame += 1
    return new_actuators, can_sends
