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
               keep_close: bool, early_brake: bool, custom_acc_speed_enabled: bool,
               custom_acc_min_enabled: bool, custom_acc_min_kph: int,
               custom_acc_auto_speed_increase_enabled: bool,
               custom_acc_auto_speed_decrease_enabled: bool, custom_acc_auto_speed_decrease_margin_m: int,
               bus1_radar: bool, rp2040_scroll_enabled: bool):
    self.bridge_lat = bridge_lat
    self.bridge_long = bridge_long
    self.alpha_long = alpha_long
    self.kick_ass = kick_ass
    self.catch_up = catch_up  # Catch up 开关：开着才允许近跟低速不套动态上限
    self.keep_close = keep_close  # Keep Close 开关：开着才允许低速贴前车时用 Comma 写 209
    self.early_brake = early_brake  # Early Brake 开关：开着才允许把 209 加速度/目标速度改成 Tesla 与 Comma 的平均值
    self.custom_acc_speed_enabled = custom_acc_speed_enabled
    self.custom_acc_min_enabled = custom_acc_min_enabled
    self.custom_acc_min_kph = custom_acc_min_kph
    self.custom_acc_auto_speed_increase_enabled = custom_acc_auto_speed_increase_enabled
    self.custom_acc_auto_speed_decrease_enabled = custom_acc_auto_speed_decrease_enabled
    self.custom_acc_auto_speed_decrease_margin_m = custom_acc_auto_speed_decrease_margin_m
    self.bus1_radar = bus1_radar
    # UI-controlled gate for USB wheel events; ACC Speed and CC.enabled also gate application.
    self.rp2040_scroll_enabled = rp2040_scroll_enabled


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
  KEEP_CLOSE_TRACK_MIN_NS = 3_000_000_000  # 同一雷达目标持续 3 秒才允许进入
  KEEP_CLOSE_REACTIVATE_NS = 3_000_000_000  # Start / Stop 各自退出后 3 秒内不再进入
  KEEP_CLOSE_MAX_STEER_DEG = 20.0  # Keep Close / Keep Close Stop 进入：方向盘转角绝对值不能超过该值
  KEEP_CLOSE_EXIT_SPEED_KPH = 10.0  # Keep Close 退出：>=该值交还 Tesla (km/h)
  KEEP_CLOSE_STOP_SPEED_KPH = 12.0  # Keep Close Stop 进入：<=该值；退出：>该值 (km/h)
  KEEP_CLOSE_STOP_EXIT_LOW_KPH = 0.5  # Keep Close Stop 退出：车速降到该值及以下则交还 Tesla (km/h)
  EARLY_BRAKE_MIN_SPEED_KPH = 20.0  # Early Brake：车速必须大于该值 (km/h)
  STEERING_OUTPUT_MAX_DEG = 359.0
  CUSTOM_ACC_SPEED_MIN_KPH = 5
  CUSTOM_ACC_SPEED_MAX_KPH = 140
  CUSTOM_ACC_SCROLL_FAST_THRESHOLD = 2
  CUSTOM_ACC_SCROLL_FAST_STEP_KPH = 5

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
    self._service_mode_frames_remaining = 0
    self.settings = TeslaSettings(False, False, False, False, False, False, False, False, True, 60, False, False, 200, False, False)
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
    self._keep_close_start_last_deactivated_ns = None
    self._keep_close_stop_last_deactivated_ns = None
    self._keep_close_track_id = -1
    self._keep_close_track_first_seen_ns = 0
    self._early_brake_streak = 0  # Early Brake 连续生效次数：断一次归零。用来把加速度从 50% 往 Comma 偏
    self.custom_acc_speed_kph = None
    self._custom_acc_auto_speed_increase_previous_map_kph = None
    self._custom_acc_auto_speed_decrease_visible = False
    self._custom_acc_auto_speed_decrease_active = False
    self._custom_acc_auto_speed_decrease_target_kph = 0
    self._custom_acc_auto_speed_decrease_step_count = 0
    self._custom_acc_auto_speed_decrease_start_distance_m = 0
    self._custom_acc_scroll_active = False
    self._custom_acc_scroll_total = 0
    self._custom_acc_scroll_fast = False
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
        False,
        True,
        60,
        False,
        False,
        200,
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
        bool(params.get_bool("CustomAccSpeedEnabled")),
        bool(params.get_bool("CustomAccMinEnabled")),
        int(np.clip(params.get("CustomAccMinKph", return_default=True),
                    self.CUSTOM_ACC_SPEED_MIN_KPH, self.CUSTOM_ACC_SPEED_MAX_KPH)),
        bool(params.get_bool("CustomAccAutoSpeedIncreaseEnabled")),
        bool(params.get_bool("CustomAccAutoSpeedDecreaseEnabled")),
        int(np.clip(params.get("CustomAccAutoSpeedDecreaseMarginM", return_default=True), 0, 500)),
        bool(params.get_bool("TeslaBus1Radar")),
        bool(params.get_bool("RP2040ScrollEnabled")),
      )
    self.settings = settings
    if params is not None and params.get_bool("TeslaServiceModeRequest"):
      self._service_mode_frames_remaining = 4
      params.put_bool("TeslaServiceModeRequest", False)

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

  def _reset_custom_acc_scroll(self):
    self._custom_acc_scroll_active = False
    self._custom_acc_scroll_total = 0
    self._custom_acc_scroll_fast = False

  def _update_custom_acc_reference_speed(self, current_speed_ms, speed_limit_ms, assisted_driving_enabled, min_speed_kph):
    if assisted_driving_enabled and self.custom_acc_speed_kph is not None:
      return

    reference_kph = round(max(float(current_speed_ms), float(speed_limit_ms)) * CV.MS_TO_KPH)
    self.custom_acc_speed_kph = int(np.clip(reference_kph,
                                            min_speed_kph,
                                            self.CUSTOM_ACC_SPEED_MAX_KPH))

  @staticmethod
  def _select_custom_acc_speed_limit(can_speed_limit_ms, amap_camera_valid, amap_camera_limit_kph):
    if amap_camera_valid:
      return float(amap_camera_limit_kph) * CV.KPH_TO_MS
    return float(can_speed_limit_ms)

  def _process_custom_acc_auto_speed_increase(self, effective_speed_limit_ms, enabled):
    map_speed_kph = round(float(effective_speed_limit_ms) * CV.MS_TO_KPH)
    if map_speed_kph <= 0:
      self._custom_acc_auto_speed_increase_previous_map_kph = None
      return

    map_speed_kph = int(np.clip(map_speed_kph, 1, self.CUSTOM_ACC_SPEED_MAX_KPH))
    previous_map_kph = self._custom_acc_auto_speed_increase_previous_map_kph
    if (enabled and previous_map_kph is not None and
        map_speed_kph > previous_map_kph and map_speed_kph > self.custom_acc_speed_kph):
      self.custom_acc_speed_kph = map_speed_kph

    self._custom_acc_auto_speed_increase_previous_map_kph = map_speed_kph

  def _reset_custom_acc_auto_speed_decrease(self):
    self._custom_acc_auto_speed_decrease_visible = False
    self._custom_acc_auto_speed_decrease_active = False
    self._custom_acc_auto_speed_decrease_target_kph = 0
    self._custom_acc_auto_speed_decrease_step_count = 0
    self._custom_acc_auto_speed_decrease_start_distance_m = 0

  def _process_custom_acc_auto_speed_decrease(self, camera_valid, camera_limit_kph, camera_distance_m,
                                              margin_m, enabled):
    if self._custom_acc_auto_speed_decrease_active:
      if not enabled or not camera_valid:
        self._reset_custom_acc_auto_speed_decrease()
        return

      if self.custom_acc_speed_kph <= self._custom_acc_auto_speed_decrease_target_kph:
        self._reset_custom_acc_auto_speed_decrease()
        return

      self._custom_acc_auto_speed_decrease_step_count += 1
      if self._custom_acc_auto_speed_decrease_step_count >= 100:
        self._custom_acc_auto_speed_decrease_step_count = 0
        self.custom_acc_speed_kph = max(
          self._custom_acc_auto_speed_decrease_target_kph,
          self.custom_acc_speed_kph - 1,
        )
        if self.custom_acc_speed_kph <= self._custom_acc_auto_speed_decrease_target_kph:
          self._reset_custom_acc_auto_speed_decrease()
      return

    if not enabled or not camera_valid:
      self._reset_custom_acc_auto_speed_decrease()
      return

    camera_limit_kph = int(camera_limit_kph)
    if self.custom_acc_speed_kph <= camera_limit_kph:
      self._reset_custom_acc_auto_speed_decrease()
      return

    speed_delta_kph = self.custom_acc_speed_kph - camera_limit_kph
    average_target_speed_ms = ((self.custom_acc_speed_kph + camera_limit_kph) / 2.0) * CV.KPH_TO_MS
    start_distance_m = average_target_speed_ms * speed_delta_kph + int(margin_m)

    self._custom_acc_auto_speed_decrease_visible = True
    self._custom_acc_auto_speed_decrease_start_distance_m = max(0, int(round(start_distance_m)))
    if int(camera_distance_m) <= start_distance_m:
      self._custom_acc_auto_speed_decrease_active = True
      self._custom_acc_auto_speed_decrease_target_kph = camera_limit_kph
      self._custom_acc_auto_speed_decrease_step_count = 0

  @staticmethod
  def _decode_custom_acc_scroll_events(scroll_frames):
    events = []
    for dat in scroll_frames:
      if len(dat) >= 4 and (dat[0] & 0x03) == 1:
        raw_ticks = dat[3] & 0x3F
        events.append(raw_ticks - 0x40 if raw_ticks & 0x20 else raw_ticks)
    return events

  def _process_custom_acc_scroll_events(self, scroll_events, enabled):
    if not enabled:
      self._reset_custom_acc_scroll()
      return

    for ticks in scroll_events:
      ticks = int(ticks)
      if ticks != 0:
        self._custom_acc_scroll_active = True
        self._custom_acc_scroll_total += ticks
        self._custom_acc_scroll_fast |= abs(ticks) >= self.CUSTOM_ACC_SCROLL_FAST_THRESHOLD
        continue

      if not self._custom_acc_scroll_active:
        continue

      total = self._custom_acc_scroll_total
      if total != 0:
        if self._custom_acc_scroll_fast:
          delta = self.CUSTOM_ACC_SCROLL_FAST_STEP_KPH if total > 0 else -self.CUSTOM_ACC_SCROLL_FAST_STEP_KPH
        else:
          delta = total
        self.custom_acc_speed_kph = int(np.clip(self.custom_acc_speed_kph + delta,
                                                self.CUSTOM_ACC_SPEED_MIN_KPH,
                                                self.CUSTOM_ACC_SPEED_MAX_KPH))
      self._reset_custom_acc_scroll()

  def _process_rp2040_scroll_deltas(self, deltas, enabled):
    """Apply each completed RP2040 gesture to the sole target speed, clamped to 5–140 km/h."""
    if not enabled:
      return
    for delta in deltas:
      self.custom_acc_speed_kph = int(np.clip(self.custom_acc_speed_kph + delta,
                                              self.CUSTOM_ACC_SPEED_MIN_KPH,
                                              self.CUSTOM_ACC_SPEED_MAX_KPH))

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    settings = self.settings
    lead = getattr(CC_SP, "leadOne", None)
    radar_track_id = (int(getattr(lead, "radarTrackId", -1))
                      if lead is not None and bool(getattr(lead, "status", False)) and bool(getattr(lead, "radar", False))
                      else -1)
    if radar_track_id != self._keep_close_track_id:
      self._keep_close_track_id = radar_track_id
      self._keep_close_track_first_seen_ns = now_nanos
    keep_close_track_ready = radar_track_id >= 0 and now_nanos - self._keep_close_track_first_seen_ns >= self.KEEP_CLOSE_TRACK_MIN_NS
    keep_close_start_reactivate_ready = (self._keep_close_start_last_deactivated_ns is None or
                                         now_nanos - self._keep_close_start_last_deactivated_ns >= self.KEEP_CLOSE_REACTIVATE_NS)
    keep_close_stop_reactivate_ready = (self._keep_close_stop_last_deactivated_ns is None or
                                        now_nanos - self._keep_close_stop_last_deactivated_ns >= self.KEEP_CLOSE_REACTIVATE_NS)

    if self._service_mode_frames_remaining > 0:
      can_sends.append((0x339, bytes.fromhex("0000000000800000"), CANBUS.vehicle))
      self._service_mode_frames_remaining -= 1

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
      apply_angle = float(np.clip(apply_angle, -self.STEERING_OUTPUT_MAX_DEG, self.STEERING_OUTPUT_MAX_DEG))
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
    # None：近跟低速，不套动态上限；有数字：Comma 纵向不能超过这个最大加速度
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
      has_lead = lead is not None and bool(getattr(lead, "status", False))
      blinker_on = CS.out.leftBlinker or CS.out.rightBlinker
      # Keep Close 两态：开着只看退出，关着只看进入；退出后不平滑，209 立刻转发 Tesla
      if self._keep_close_active:
        # 退出：开关关掉 / 没有 leadOne / 车速>=10km/h / Tesla 加速度已经 >= Comma
        if (not settings.keep_close or not has_lead or current_speed >= self.KEEP_CLOSE_EXIT_SPEED_KPH or
            stock_accel >= CS.comma2B9Accel):
          self._keep_close_active = False
          self._keep_close_start_last_deactivated_ns = now_nanos
      # 禁用:keep close start,经常在前面没车但是有横向往来人车物体事突然窜出去
      elif (False and settings.keep_close and has_lead and keep_close_track_ready and keep_close_start_reactivate_ready and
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
          self._keep_close_stop_last_deactivated_ns = now_nanos
      elif (settings.keep_close and not keep_close_active and has_lead and keep_close_track_ready and keep_close_stop_reactivate_ready and
            float(getattr(lead, "dRel", 1e3)) < self.KEEP_CLOSE_DREL_M and
            abs(CS.out.steeringAngleDeg) <= self.KEEP_CLOSE_MAX_STEER_DEG and
            float(getattr(lead, "vLead", 0.0)) <= 0.0 and
            0.0 < current_speed <= self.KEEP_CLOSE_STOP_SPEED_KPH and
            stock_accel < CS.comma2B9Accel):
        # 进入：开关开、Start 未激活、leadOne 在 15m 内、|方向盘|<=20、前车速度<=0、0<车速<=12、Tesla 加速度 < Comma
        self._keep_close_stop_active = True
      keep_close_stop_active = self._keep_close_stop_active
      kick_ass_active = (settings.kick_ass and not CC_SP.kickAssNavigationBlocked and
                         not CC_SP.leadOne.status and cruise_speed >= 80.0 and
                         current_speed < cruise_speed and
                         current_speed > 60.0 and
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
        # Preserve FSD v14 Lite's stock acceleration profile; only apply the optional jerk limits.
        can_sends.append(self.tesla_can.create_longitudinal_209_bridge(das_long_to_send, None, self.jerk_limits))
        self.das_long_control_counter_last = long_counter
    else:
      if self._keep_close_active:
        self._keep_close_active = False
        self._keep_close_start_last_deactivated_ns = now_nanos
      if self._keep_close_stop_active:
        self._keep_close_stop_active = False
        self._keep_close_stop_last_deactivated_ns = now_nanos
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
          # Preserve FSD v14 Lite's stock acceleration limits in the bridged 0x2B9 message.
          can_sends.append(self.tesla_can.create_longitudinal_bridge(CS.das_control, None))
          self.das_control_counter_last = stock_counter
      else:
        self.das_control_counter_last = None
    else:
      self.das_control_counter_last = None

    reference_min_kph = settings.custom_acc_min_kph if settings.custom_acc_min_enabled else self.CUSTOM_ACC_SPEED_MIN_KPH
    effective_speed_limit_ms = self._select_custom_acc_speed_limit(
      CS.out_sp.speedLimit,
      getattr(CC_SP, "amapSpeedCameraValid", False),
      getattr(CC_SP, "amapSpeedCameraLimitKph", 0),
    )
    self._update_custom_acc_reference_speed(CS.out.vEgo, effective_speed_limit_ms, CC.enabled, reference_min_kph)

    custom_acc_auto_speed_increase_active = (settings.custom_acc_speed_enabled and
                                             settings.custom_acc_auto_speed_increase_enabled and CC.enabled)
    self._process_custom_acc_auto_speed_increase(effective_speed_limit_ms, custom_acc_auto_speed_increase_active)

    custom_acc_auto_speed_decrease_enabled = (settings.custom_acc_speed_enabled and
                                              settings.custom_acc_auto_speed_decrease_enabled and CC.enabled)
    self._process_custom_acc_auto_speed_decrease(
      getattr(CC_SP, "amapSpeedCameraValid", False),
      getattr(CC_SP, "amapSpeedCameraLimitKph", 0),
      getattr(CC_SP, "amapSpeedCameraDistanceMeters", 0),
      settings.custom_acc_auto_speed_decrease_margin_m,
      custom_acc_auto_speed_decrease_enabled,
    )
    CS.autoSpeedDecreaseVisible = self._custom_acc_auto_speed_decrease_visible
    CS.autoSpeedDecreaseActive = self._custom_acc_auto_speed_decrease_active
    CS.autoSpeedDecreaseStartDistanceMeters = self._custom_acc_auto_speed_decrease_start_distance_m

    custom_acc_scroll_active = settings.custom_acc_speed_enabled and not settings.bus1_radar and CC.enabled
    scroll_events = self._decode_custom_acc_scroll_events(CS.custom_acc_scroll_frames) if custom_acc_scroll_active else []
    self._process_custom_acc_scroll_events(scroll_events, custom_acc_scroll_active)
    # Keep USB wheel adjustment after automatic speed changes, before emitting 0x389.
    self._process_rp2040_scroll_deltas(
      CS.rp2040_scroll_deltas,
      settings.custom_acc_speed_enabled and settings.rp2040_scroll_enabled and CC.enabled,
    )

    custom_acc_bridge_active = settings.custom_acc_speed_enabled and not autopark
    if custom_acc_bridge_active and CS.das_status2_updated and CS.das_status2_raw is not None:
      can_sends.append(self.tesla_can.create_custom_acc_speed(CS.das_status2_raw, self.custom_acc_speed_kph))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_mixed

    self.frame += 1
    return new_actuators, can_sends
