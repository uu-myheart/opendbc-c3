import math

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams, TeslaFlags


def get_steer_ctrl_type(flags: int, ctrl_type: int) -> int:
  if flags & TeslaFlags.FSD_14:
    return {1: 2, 2: 1}.get(ctrl_type, ctrl_type)
  else:
    return ctrl_type


class TeslaCAN:
  def __init__(self, CP, packer, vehicle_packer=None):
    self.CP = CP
    self.packer = packer
    if vehicle_packer is None:
      from opendbc.can.packer import CANPacker
      vehicle_packer = CANPacker("tesla_modely_das_bodycontrols")
    self.vehicle_packer = vehicle_packer

  def create_steering_control(self, angle, enabled, control_type=None, haptic_request=0):
    # On FSD 14+, ANGLE_CONTROL behavior changed to allow user winddown while actuating.
    # with openpilot, after overriding w/ ANGLE_CONTROL the wheel snaps back to the original angle abruptly
    # so we now use LANE_KEEP_ASSIST to match stock FSD.
    # see carstate.py for more details
    # control_type is already in the vehicle's wire format when supplied by the
    # stock AP/FSD bridge. Otherwise use openpilot's ANGLE_CONTROL equivalent.
    steer_control_type = int(control_type) if enabled and control_type is not None else get_steer_ctrl_type(self.CP.flags, 1 if enabled else 0)
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": int(haptic_request),
      "DAS_steeringControlType": steer_control_type,
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active):
    set_speed = min(max(v_ego + accel, 0) * CV.MS_TO_KPH, 400)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": CarControllerParams.JERK_LIMIT_MIN,
      "DAS_jerkMax": CarControllerParams.JERK_LIMIT_MAX,
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_longitudinal_bridge(self, stock_control, accel_max_limit):
    values = dict(stock_control)
    values.pop("DAS_controlChecksum", None)
    # None 表示近跟低速不套动态上限，原车加速度原样发出
    if accel_max_limit is not None:
      accel_max = min(float(values["DAS_accelMax"]), accel_max_limit)
      values["DAS_accelMax"] = accel_max
      values["DAS_accelMin"] = min(float(values["DAS_accelMin"]), accel_max)
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_longitudinal_209_bridge(self, stock_control, accel_max_limit, jerk_limits=None):
    accel_fwd_t0 = float(stock_control["DAS_velocityProfile_accelFwd_t0"])
    # None 表示近跟低速不套动态上限，原车加速度原样发出
    if accel_max_limit is not None:
      accel_fwd_t0 = min(accel_fwd_t0, accel_max_limit)
    accel_fwd_t0 = math.floor(((accel_fwd_t0 + 0.216) / 0.012) + 1e-9) * 0.012 - 0.216
    jerk_t0t1 = float(stock_control["DAS_velocityProfile_jerkFwd_t0t1"])
    jerk_t1t2 = float(stock_control["DAS_velocityProfile_jerkFwd_t1t2"])
    if jerk_limits is not None:
      jerk_min, jerk_max = jerk_limits
      jerk_t0t1 = min(max(jerk_t0t1, jerk_min), jerk_max)
      jerk_t1t2 = min(max(jerk_t1t2, jerk_min), jerk_max)
    values = {
      "DAS_longControlCounter": int(stock_control["DAS_longControlCounter"]),
      "DAS_gearRequest": int(stock_control["DAS_gearRequest"]),
      "DAS_velocityProfile_accelFwd_t0": accel_fwd_t0,
      "DAS_velocityProfile_jerkFwd_t0t1": jerk_t0t1,
      "DAS_velocityProfile_futureTargetSpeedFwd": float(stock_control["DAS_velocityProfile_futureTargetSpeedFwd"]),
      "DAS_velocityProfile_jerkFwd_t1t2": jerk_t1t2,
      "DAS_velocityProfile_maxAllowedTargetErrorReg": float(stock_control["DAS_velocityProfile_maxAllowedTargetErrorReg"]),
      "DAS_velocityProfile_calcDelay": float(stock_control["DAS_velocityProfile_calcDelay"]),
      "DAS_longControlStack": 3,
    }
    return self.packer.make_can_msg("DAS_longControl", CANBUS.party, values)

  def create_custom_acc_speed(self, stock_status2, target_kph):
    # T-CAN: DAS_accSpeedLimit is bits 0-8 at 0.4 mph/bit.
    raw_acc_speed = round(float(target_kph) / 1.609344 / 0.4)
    dat = bytearray(stock_status2)
    if len(dat) != 8:
      raise ValueError("DAS_status2 must be 8 bytes")

    dat[0] = raw_acc_speed & 0xFF
    dat[1] = (dat[1] & 0xFE) | ((raw_acc_speed >> 8) & 0x01)

    class _ChecksumSignal:
      start_bit = 56

    dat[7] = tesla_checksum(0x389, _ChecksumSignal(), dat)
    return 0x389, bytes(dat), CANBUS.party

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)

  def create_cancel_turn_indicator_request(self, stock_body_controls, bus=CANBUS.vehicle):
    values = dict(stock_body_controls)
    values.pop("DAS_bodyControlsChecksum", None)
    values["DAS_turnIndicatorRequest"] = 3  # CANCEL
    values["DAS_bodyControlsCounter"] = (int(values["DAS_bodyControlsCounter"]) + 1) % 16
    addr, dat, out_bus = self.vehicle_packer.make_can_msg("DAS_bodyControls", bus, values)
    dat = bytearray(dat)
    if len(dat) >= 8:
      class _Sig:
        start_bit = 56
      dat[7] = tesla_checksum(addr, _Sig(), dat)
    return addr, bytes(dat), out_bus


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF
