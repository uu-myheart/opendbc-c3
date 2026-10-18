import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL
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
  def __init__(self, bridge_lat: bool, bridge_long: bool, alpha_long: bool, kick_ass: bool, catch_up: bool,
               keep_close: bool, early_brake: bool, lane_manage: bool = False, prevent_early_right: bool = False,
               prevent_early_start_m: int = 200, prevent_early_end_m: int = 800, prevent_early_left: bool = False,
               prevent_left_on_straight: bool = False):
    self.bridge_lat = bridge_lat
    self.bridge_long = bridge_long
    self.alpha_long = alpha_long
    self.kick_ass = kick_ass
    self.catch_up = catch_up  # Catch up 开关：开着才允许近跟低速不套动态上限
    self.keep_close = keep_close  # Keep Close 开关：开着才允许低速贴前车时用 Comma 写 209
    self.early_brake = early_brake  # Early Brake 开关：开着才允许把 209 加速度/目标速度改成 Tesla 与 Comma 的平均值
    self.lane_manage = lane_manage
    self.prevent_early_right = prevent_early_right
    self.prevent_early_start_m = prevent_early_start_m
    self.prevent_early_end_m = prevent_early_end_m
    self.prevent_early_left = prevent_early_left
    self.prevent_left_on_straight = prevent_left_on_straight


class CarController(CarControllerBase):
  JERK_SIGNAL_MIN = -15.36
  JERK_SIGNAL_MAX = 15.24
  JERK_LIMIT_DEFAULT_MIN = -3.0
  JERK_LIMIT_DEFAULT_MAX = 3.0
  FOLLOW_UNLIMIT_DREL_M = 35.0  # 近跟不限制动态加速度：前车距离阈值 (m)
  FOLLOW_UNLIMIT_SPEED_KPH = 60.0  # 近跟不限制动态加速度：车速阈值 (km/h)
  ACCEL_MAX_SLEW_DOWN = 0.6  # 近跟不限制结束后，允许的最大加速度每秒最多下降这么多 (m/s^2)
  KICK_ASS_MAX_STEER_DEG = 10.0  # Kick Ass 方向盘转角硬限，超过正负该值不触发
  KEEP_CLOSE_DREL_M = 15.0  # Keep Close / Keep Close Stop 进入：前车距离必须小于该值 (m)
  KEEP_CLOSE_MAX_STEER_DEG = 20.0  # Keep Close / Keep Close Stop 进入：方向盘转角绝对值不能超过该值
  KEEP_CLOSE_EXIT_SPEED_KPH = 10.0  # Keep Close 退出：>=该值交还 Tesla (km/h)
  KEEP_CLOSE_STOP_SPEED_KPH = 12.0  # Keep Close Stop 进入：<=该值；退出：>该值 (km/h)
  KEEP_CLOSE_STOP_EXIT_LOW_KPH = 0.5  # Keep Close Stop 退出：车速降到该值及以下则交还 Tesla (km/h)
  EARLY_BRAKE_MIN_SPEED_KPH = 20.0  # Early Brake：车速必须大于该值 (km/h)
  PREVENT_EARLY_RIGHT_TURN_TYPE = 3  # 高德 IconType：右转
  PREVENT_EARLY_LEFT_TURN_TYPE = 2  # 高德 IconType：左转
  PREVENT_EARLY_MAX_SPEED_KPH = 80.0  # Early Left / Early Right 共用
  PREVENT_LEFT_ON_STRAIGHT_MAX_SPEED_KPH = 80.0
  PREVENT_NAV_MAX_AGE_MS = 1500
  PREVENT_LANE_CHANGE_BLEND_S = 0.5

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
    self.settings = TeslaSettings(False, False, False, False, False, False, False)
    self.prevent_nav_valid = False
    self.prevent_nav_connected = False
    self.prevent_nav_age_ms = 0xFFFFFFFF
    self.prevent_nav_mode = ""
    self.prevent_nav_has_turn = False
    self.prevent_nav_turn_type = 0
    self.prevent_nav_distance_m = 0
    self.lane_recommends_straight = False
    self.leftmost_lane_is_only_left = False
    self.prevent_lane_change_blending = False
    self.prevent_lane_change_blend_done = False
    self.prevent_lane_change_blend_wheel = 0.0
    self.prevent_lane_change_blend_start_nanos = 0
    self.prevent_lane_change_blend_rate = 0.0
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
    # 上一帧是否处于「近跟低速、不套动态上限」
    self._follow_unlimit_active = False
    self._keep_close_active = False  # Keep Close Start：开=Comma 写 209；关=转发 Tesla。进入后保持，直到退出条件
    self._keep_close_stop_active = False  # Keep Close Stop：跟停时 Comma 写 209，与 Start 互斥
    self._early_brake_streak = 0  # Early Brake 连续生效次数：断一次归零。用来把加速度从 50% 往 Comma 偏
    # 正在往曲线靠拢的允许最大加速度；None 表示当前没有在过渡
    self._accel_max_slew = None

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def update_params(self, params) -> None:
    if params is None:
      settings = TeslaSettings(
        bool(self.CP_SP.flags & TeslaFlagsSP.FSD_BRIDGE_LAT),
        bool(self.CP_SP.flags & TeslaFlagsSP.FSD_LONG_CHILL),
        bool(self.CP.openpilotLongitudinalControl),
        False,
        False,
        False,
        False,
      )
    else:
      settings = TeslaSettings(
        bool(params.get_bool("TeslaFsdBridgeLat")),
        bool(params.get_bool("TeslaFsdLongChill")),
        bool(params.get_bool("AlphaLongitudinalEnabled")),
        bool(params.get_bool("TeslaKickAss")),
        bool(params.get_bool("TeslaCatchUp")),
        bool(params.get_bool("TeslaKeepClose")),
        bool(params.get_bool("TeslaEarlyBrake")),
        bool(params.get_bool("TeslaLaneManage")),
        bool(params.get_bool("TeslaPreventEarlyRight")),
        int(params.get("TeslaPreventEarlyDistanceStart")),
        int(params.get("TeslaPreventEarlyDistanceEnd")),
        bool(params.get_bool("TeslaPreventEarlyLeft")),
        bool(params.get_bool("TeslaPreventLeftOnStraight")),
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
    """按当前车速插值得到动态加速度上限（曲线目标值）。"""
    speed_kph = v_ego * 3.6
    accel_max = np.interp(
      speed_kph,
      [self.fsd_long_chill_speed_start, self.fsd_long_chill_speed_end],
      [self.fsd_long_chill_accel_start, self.fsd_long_chill_accel_end],
    )
    return np.floor((accel_max + 1e-9) / 0.04) * 0.04

  def _close_follow_unlimit(self, CC_SP, v_ego):
    """Catch up 打开时：25m 内有前车且车速 <= 35km/h，不套动态加速度上限。开关关着则始终限制。"""
    if not self.settings.catch_up:
      return False
    lead = getattr(CC_SP, "leadOne", None)
    if lead is None or not bool(getattr(lead, "status", False)):
      return False
    return float(getattr(lead, "dRel", 1e3)) < self.FOLLOW_UNLIMIT_DREL_M and (v_ego * 3.6) <= self.FOLLOW_UNLIMIT_SPEED_KPH

  def _get_accel_max_limit(self, v_ego, CC_SP):
    """这一帧允许的最大加速度。返回 None 表示不加动态上限；返回数字表示指令不能超过它。
    刚从近跟不限制里出来时，从这个值慢慢降到当前车速对应的曲线，避免加速度突然被砍。"""
    target = float(self._get_fsd_long_chill_accel_max(v_ego))
    if self._close_follow_unlimit(CC_SP, v_ego):
      self._follow_unlimit_active = True
      self._accel_max_slew = None
      return None

    if self._follow_unlimit_active:
      self._follow_unlimit_active = False
      self._accel_max_slew = CarControllerParams.ACCEL_MAX
    elif self._accel_max_slew is None:
      self._accel_max_slew = target

    if self._accel_max_slew > target:
      self._accel_max_slew = max(target, self._accel_max_slew - self.ACCEL_MAX_SLEW_DOWN * DT_CTRL)
    else:
      self._accel_max_slew = target
    return self._accel_max_slew


  def _prevent_early_active(self, CC, CS, lat_active: bool, blinker: bool, turn_type: int, enabled: bool) -> bool:
    settings = self.settings
    if not (settings.lane_manage and enabled and settings.bridge_lat and lat_active and bool(getattr(CC, "enabled", False))):
      return False
    if not blinker:
      return False
    # 用米/秒比，避免公里/小时来回换算后比阈值大一丁点。
    if CS.out.vEgo > self.PREVENT_EARLY_MAX_SPEED_KPH * CV.KPH_TO_MS:
      return False
    if CS.out.vCruise > self.PREVENT_EARLY_MAX_SPEED_KPH + 1e-3:
      return False
    if not (self.prevent_nav_valid and self.prevent_nav_connected and
            self.prevent_nav_age_ms <= self.PREVENT_NAV_MAX_AGE_MS and
            str(self.prevent_nav_mode).upper() == "REALTIME" and
            self.prevent_nav_has_turn and
            self.prevent_nav_turn_type == turn_type):
      return False
    return settings.prevent_early_start_m <= self.prevent_nav_distance_m <= settings.prevent_early_end_m

  def _prevent_early_right_active(self, CC, CS, lat_active: bool) -> bool:
    return self._prevent_early_active(
      CC, CS, lat_active, CS.out.rightBlinker, self.PREVENT_EARLY_RIGHT_TURN_TYPE, self.settings.prevent_early_right)

  def _prevent_early_left_active(self, CC, CS, lat_active: bool) -> bool:
    return self._prevent_early_active(
      CC, CS, lat_active, CS.out.leftBlinker, self.PREVENT_EARLY_LEFT_TURN_TYPE, self.settings.prevent_early_left)

  def _prevent_left_on_straight_active(self, CC, CS, lat_active: bool) -> bool:
    settings = self.settings
    if not (settings.lane_manage and settings.prevent_left_on_straight and settings.bridge_lat and lat_active and bool(getattr(CC, "enabled", False))):
      return False
    if not CS.out.leftBlinker:
      return False
    if CS.out.vEgo > self.PREVENT_LEFT_ON_STRAIGHT_MAX_SPEED_KPH * CV.KPH_TO_MS:
      return False
    if CS.out.vCruise > self.PREVENT_LEFT_ON_STRAIGHT_MAX_SPEED_KPH + 1e-3:
      return False
    if not self.leftmost_lane_is_only_left:
      return False
    if not (self.prevent_nav_valid and self.prevent_nav_connected and
            self.prevent_nav_age_ms <= self.PREVENT_NAV_MAX_AGE_MS and
            str(self.prevent_nav_mode).upper() == "REALTIME"):
      return False
    return self.lane_recommends_straight

  def _reset_prevent_lane_change_blend(self) -> None:
    self.prevent_lane_change_blending = False
    self.prevent_lane_change_blend_done = False

  def _prevent_lane_change_blend_angle(self, comma_angle: float, wheel_angle: float, now_nanos: int) -> float:
    if not self.prevent_lane_change_blending and not self.prevent_lane_change_blend_done:
      self.prevent_lane_change_blend_wheel = wheel_angle
      self.prevent_lane_change_blend_start_nanos = now_nanos
      self.prevent_lane_change_blend_rate = abs(comma_angle - wheel_angle) / self.PREVENT_LANE_CHANGE_BLEND_S
      self.prevent_lane_change_blending = self.prevent_lane_change_blend_rate > 0.0
      self.prevent_lane_change_blend_done = not self.prevent_lane_change_blending
      if self.prevent_lane_change_blend_done:
        return comma_angle
    if self.prevent_lane_change_blend_done or not self.prevent_lane_change_blending:
      return comma_angle
    elapsed = (now_nanos - self.prevent_lane_change_blend_start_nanos) / 1e9
    if elapsed < 0.0:
      elapsed = 0.0
    budget = self.prevent_lane_change_blend_rate * elapsed
    delta = comma_angle - self.prevent_lane_change_blend_wheel
    if elapsed >= self.PREVENT_LANE_CHANGE_BLEND_S or abs(delta) <= budget:
      self.prevent_lane_change_blending = False
      self.prevent_lane_change_blend_done = True
      return comma_angle
    return self.prevent_lane_change_blend_wheel + float(np.copysign(budget, delta))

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
    prevent_early_right_active = self._prevent_early_right_active(CC, CS, lat_active)
    prevent_early_left_active = self._prevent_early_left_active(CC, CS, lat_active)
    prevent_left_on_straight_active = self._prevent_left_on_straight_active(CC, CS, lat_active)
    CS.preventEarlyRightActive = prevent_early_right_active
    CS.preventEarlyLeftActive = prevent_early_left_active
    CS.preventLeftOnStraightActive = prevent_left_on_straight_active
    prevent_lane_active = prevent_early_right_active or prevent_early_left_active or prevent_left_on_straight_active
    if not prevent_lane_active:
      self._reset_prevent_lane_change_blend()

    if self.frame % CarControllerParams.STEER_STEP == 0:
      fsd_bridge_active = settings.bridge_lat
      if fsd_bridge_active:
        if prevent_lane_active:
          desired_angle = actuators.steeringAngleDeg
          self.apply_angle_last = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                              CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
          apply_angle = self.apply_angle_last
          apply_angle, steer_enabled = self.coop_steer.update(
            apply_angle, lat_active, self.CP_SP, CS, self.VM, apply_limits=True)
          apply_angle = self._prevent_lane_change_blend_angle(apply_angle, CS.out.steeringAngleDeg, now_nanos)
          self.apply_angle_mixed = apply_angle
          can_sends.append(self.tesla_can.create_steering_control(apply_angle, steer_enabled))
        else:
          # Tesla CAN steering angles use the opposite sign from openpilot's convention.
          stock = CS.das_steering_control
          apply_angle = -float(stock["DAS_steeringAngleRequest"])
          apply_angle, steer_enabled = self.coop_steer.update(
            apply_angle, lat_active, self.CP_SP, CS, self.VM, apply_limits=not fsd_bridge_active)
          self.apply_angle_mixed = apply_angle
          can_sends.append(self.tesla_can.create_steering_control(
            apply_angle,
            True,
            control_type=int(stock["DAS_steeringControlType"]),
            haptic_request=stock["DAS_steeringHapticRequest"],
          ))
      else:
        desired_angle = actuators.steeringAngleDeg
        self.apply_angle_last = apply_steer_angle_limits_vm(desired_angle, self.apply_angle_last, CS.out.vEgoRaw,
                                                            CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
        apply_angle = self.apply_angle_last
        apply_angle, steer_enabled = self.coop_steer.update(
          apply_angle, lat_active, self.CP_SP, CS, self.VM, apply_limits=not fsd_bridge_active)
        self.apply_angle_mixed = apply_angle
        can_sends.append(self.tesla_can.create_steering_control(apply_angle, steer_enabled))
      self.fsd_bridge_active = fsd_bridge_active

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    stock_aeb = CS.out.stockAeb
    autopark = getattr(CS, "autopark", False)
    alpha_long = settings.alpha_long
    bridge_long = settings.bridge_long
    bridge_stock_long = bridge_long and not alpha_long
    # None：近跟低速，不套动态上限；有数字：Comma/Tesla 纵向都不能超过这个最大加速度
    accel_max_limit = self._get_accel_max_limit(CS.out.vEgo, CC_SP)

    accel_max = CarControllerParams.ACCEL_MAX if accel_max_limit is None else min(CarControllerParams.ACCEL_MAX, accel_max_limit)
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max)) if CC.longActive else 0.0
    CS.comma2B9Accel = accel
    CS.comma2B9Speed = min(max(CS.out.vEgo + accel, 0.0) * CV.MS_TO_KPH, 400.0)

    # Bridge Long processes stock stack 3 DAS_longControl only while stock
    # longitudinal is selected and cruise is active.
    das_long = getattr(CS, "das_long_control", None)
    kick_ass_active = False
    keep_close_active = False
    keep_close_stop_active = False
    early_brake_active = False
    if bridge_stock_long and CS.out.cruiseState.enabled and not autopark and not stock_aeb and das_long is not None:
      cruise_speed = CS.out.vCruise
      current_speed = CS.out.vEgo * CV.MS_TO_KPH
      stock_accel = float(das_long["DAS_velocityProfile_accelFwd_t0"])
      stock_speed = float(das_long["DAS_velocityProfile_futureTargetSpeedFwd"])
      lead = getattr(CC_SP, "leadOne", None)
      has_lead = lead is not None and bool(getattr(lead, "status", False))
      blinker_on = CS.out.leftBlinker or CS.out.rightBlinker
      # Keep Close 两态：开着只看退出，关着只看进入；退出后不平滑，209 立刻转发 Tesla
      if self._keep_close_active:
        # 退出：开关关掉 / 没有 leadOne / 车速>=10km/h / Tesla 加速度已经 >= Comma
        if (not settings.keep_close or not has_lead or current_speed >= self.KEEP_CLOSE_EXIT_SPEED_KPH or
            stock_accel >= CS.comma2B9Accel):
          self._keep_close_active = False
      # 禁用:keep close start,经常在前面没车但是有横向往来人车物体事突然窜出去
      elif (false and settings.keep_close and has_lead and
            float(getattr(lead, "dRel", 1e3)) < self.KEEP_CLOSE_DREL_M and
            abs(CS.out.steeringAngleDeg) <= self.KEEP_CLOSE_MAX_STEER_DEG and
            float(getattr(lead, "vLead", 0.0)) > 0.0 and
            current_speed == 0.0 and
            CS.comma2B9Accel > 0.0 and stock_accel == 0.0 and
            not blinker_on):
        # 进入：开关开、leadOne 在 15m 内、|方向盘|<=20、前车速度>0、车速为 0、Comma 要加油、Tesla 加速度为 0、转向灯未开
        self._keep_close_active = True
      keep_close_active = self._keep_close_active
      # Keep Close Stop：Keep Close Start 未激活时才能进入；开着只看退出
      if self._keep_close_stop_active:
        # 退出：开关关 / 没 leadOne / 车速<=0.5 或 >12 / Tesla 加速度 > Comma
        if (not settings.keep_close or not has_lead or current_speed <= self.KEEP_CLOSE_STOP_EXIT_LOW_KPH or
            current_speed > self.KEEP_CLOSE_STOP_SPEED_KPH or stock_accel > CS.comma2B9Accel):
          self._keep_close_stop_active = False
      elif (settings.keep_close and not keep_close_active and has_lead and
            float(getattr(lead, "dRel", 1e3)) < self.KEEP_CLOSE_DREL_M and
            abs(CS.out.steeringAngleDeg) <= self.KEEP_CLOSE_MAX_STEER_DEG and
            float(getattr(lead, "vLead", 0.0)) <= 0.0 and
            0.0 < current_speed <= self.KEEP_CLOSE_STOP_SPEED_KPH and
            stock_accel < CS.comma2B9Accel):
        # 进入：开关开、Start 未激活、leadOne 在 15m 内、|方向盘|<=20、前车速度<=0、0<车速<=12、Tesla 加速度 < Comma
        self._keep_close_stop_active = True
      keep_close_stop_active = self._keep_close_stop_active
      kick_ass_active = (settings.kick_ass and not CC_SP.kickAssNavigationBlocked and
                         not CC_SP.leadOne.status and cruise_speed >= 74.0 and
                         current_speed < cruise_speed and
                         current_speed > 30.0 and
                         abs(CS.out.steeringAngleDeg) <= self.KICK_ASS_MAX_STEER_DEG and
                         not blinker_on and
                         -0.2 < stock_accel <= 0.04 and CS.comma2B9Accel > stock_accel and CS.comma2B9Accel > 0.0)
      early_brake_active = (settings.early_brake and has_lead and
                            #bool(getattr(lead, "radar", False)) and
                            stock_accel > CS.comma2B9Accel and
                            float(getattr(lead, "vRel", 0.0)) < 0.0 and
                            not keep_close_active and not keep_close_stop_active and
                            not blinker_on and
                            current_speed > self.EARLY_BRAKE_MIN_SPEED_KPH)
      if early_brake_active:
        self._early_brake_streak += 1
      else:
        self._early_brake_streak = 0

      long_counter = int(das_long["DAS_longControlCounter"])
      if long_counter != self.das_long_control_counter_last:
        das_long_to_send = dict(das_long)
        if keep_close_active or keep_close_stop_active:
          # 停车时 Tesla 目标速度常为 0，只写加速度 APS 仍可能不走，所以加速度和目标速度一起用 Comma
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = CS.comma2B9Accel
          das_long_to_send["DAS_velocityProfile_futureTargetSpeedFwd"] = CS.comma2B9Speed
        elif kick_ass_active:
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = min(stock_accel + 0.12, CS.comma2B9Accel)
        elif early_brake_active:
          # 第 1 次 20% Comma，之后这个函数每多生效一次 +0.8%(每帧增加3.2%)，最多 100%。目标速度按同一占比
          sp_share = min(1.0, 0.2 + 0.008 * (self._early_brake_streak - 1))
          das_long_to_send["DAS_velocityProfile_accelFwd_t0"] = stock_accel * (1.0 - sp_share) + CS.comma2B9Accel * sp_share
          das_long_to_send["DAS_velocityProfile_futureTargetSpeedFwd"] = stock_speed * (1.0 - sp_share) + CS.comma2B9Speed * sp_share
        can_sends.append(self.tesla_can.create_longitudinal_209_bridge(das_long_to_send, accel_max_limit, self.jerk_limits))
        self.das_long_control_counter_last = long_counter
    else:
      self.das_long_control_counter_last = None
      self._early_brake_streak = 0
    CS.kickAssActive = kick_ass_active
    CS.catchUpActive = accel_max_limit is None
    CS.keepCloseActive = keep_close_active
    CS.keepCloseStopActive = keep_close_stop_active
    CS.earlyBrakeActive = early_brake_active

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
          can_sends.append(self.tesla_can.create_longitudinal_bridge(CS.das_control, accel_max_limit))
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
