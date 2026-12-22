import math
import time
import numpy as np
import constants as const
import communication as comm

# ワールド座標系の現在姿勢 [x, y, theta(rad)]
pose = np.array([0.0, 0.0, 0.0], dtype=float)


# 正面オフセット（機体物理座標系 -> ユーザー定義の正面座標系）
_front_offset_rad = math.radians(getattr(const, "FRONT_OFFSET_DEG", 0.0))


def set_front_offset_deg(offset_deg: float, reset_current_pose: bool = False):
  """後から正面方向（+X）を度数法で再定義する。"""
  global _front_offset_rad
  _front_offset_rad = math.radians(float(offset_deg))
  if reset_current_pose:
    reset_pose(0.0, 0.0, 0.0)


def get_front_offset_deg() -> float:
  return math.degrees(_front_offset_rad)


def _rotate_2d(x: float, y: float, angle_rad: float):
  c, s = math.cos(angle_rad), math.sin(angle_rad)
  return c * x - s * y, s * x + c * y


def build_ik_matrix(wheel_angles=None, robot_radius=None):
  """機体速度 (vx, vy, omega) -> 車輪速度 (v1, v2, v3) の 3x3 行列"""
  angles = const.WHEEL_ANGLES if wheel_angles is None else wheel_angles
  radius = const.ROBOT_RADIUS if robot_radius is None else robot_radius
  return np.array(
      [[math.cos(a), math.sin(a), radius] for a in angles],
      dtype=float,
  )


def build_fk_matrix(wheel_angles=None, robot_radius=None):
  """車輪速度 (v1, v2, v3) -> 機体速度 (vx, vy, omega) の 3x3 行列"""
  angles = (
      getattr(const, "ODOM_WHEEL_ANGLES", const.WHEEL_ANGLES)
      if wheel_angles is None
      else wheel_angles
  )
  radius = const.ROBOT_RADIUS if robot_radius is None else robot_radius
  ik = build_ik_matrix(angles, radius)
  return np.linalg.inv(ik)


IK_MATRIX = build_ik_matrix(const.WHEEL_ANGLES, const.ROBOT_RADIUS)
FK_MATRIX = build_fk_matrix(
    getattr(const, "ODOM_WHEEL_ANGLES", const.WHEEL_ANGLES),
    const.ROBOT_RADIUS,
)


def reset_pose(x=0.0, y=0.0, theta_rad=0.0):
  """ワールド姿勢をリセットする。"""
  global pose
  pose = np.array([float(x), float(y), float(theta_rad)], dtype=float)


def _wrap_angle(angle):
  """角度を [-pi, pi) に正規化する。"""
  return (angle + math.pi) % (2.0 * math.pi) - math.pi


def omni_inverse_kinematics(vx, vy, omega):
  """正面基準の (vx, vy, omega) -> 物理座標系へ回してから PWM 算出"""
  # 逆向きになる場合は -_front_offset_rad に変更して確認
  vx_phys, vy_phys = _rotate_2d(vx, vy, -_front_offset_rad)
  twist = np.array([vx_phys, vy_phys, omega], dtype=float)
  wheel_vel = IK_MATRIX @ twist

  max_v = max(float(np.max(np.abs(wheel_vel))), 1.0)
  pwm = (wheel_vel / max_v) * const.SCALE
  p1, p2, p3 = pwm.astype(int).tolist()
  return p1, p2, p3


def _encs_to_wheel_displacements(encs, prev_encs):
  """エンコーダ差分 [dc1, dc2, dc3] から受動輪移動量 [ds1, ds2, ds3] [m] を返す。"""
  idx = getattr(const, "ODOM_ENC_INDICES", (3, 4, 5))
  if len(idx) != 3:
    raise ValueError(f"ODOM_ENC_INDICES は3要素必要です: {idx}")

  required_len = max(idx) + 1
  if len(encs) < required_len or len(prev_encs) < required_len:
    raise ValueError(
        f"エンコーダ長が不足しています (必要: {required_len}, "
        f"encs: {len(encs)}, prev_encs: {len(prev_encs)})"
    )

  signs = getattr(const, "ODOM_ENC_SIGNS", (1, 1, 1))
  if len(signs) != 3:
    raise ValueError(f"ODOM_ENC_SIGNS は3要素必要です: {signs}")

  radius = getattr(const, "ODOM_WHEEL_RADIUS", const.WHEEL_RADIUS)
  ppr = getattr(const, "ODOM_PPR", const.PPR)
  gear = getattr(const, "ODOM_GEAR_RATIO", 1.0)
  meters_per_pulse = (2.0 * math.pi * radius) / (ppr * gear)

  deltas = np.array(
      [(encs[i] - prev_encs[i]) * s for i, s in zip(idx, signs)],
      dtype=float,
  )
  return (deltas * meters_per_pulse).tolist()


def omni_forward_kinematics(ds1, ds2, ds3):
  """各輪移動量 [m] -> 機体微小変位 (dx_b, dy_b, dtheta) [m, m, rad]"""
  ds = np.array([ds1, ds2, ds3], dtype=float)
  dx_b, dy_b, dtheta = FK_MATRIX @ ds
  return float(dx_b), float(dy_b), float(dtheta)


def update_odometry(encs, prev_encs):
  """受動輪差分から正面基準のワールド pose [x, y, theta] を更新する。"""
  global pose
  ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
  dx_phys, dy_phys, dtheta = omni_forward_kinematics(ds1, ds2, ds3)

  # IK 側を - にしたら、こちらは +_front_offset_rad に合わせる
  dx_b, dy_b = _rotate_2d(dx_phys, dy_phys, _front_offset_rad)

  theta = pose[2]
  dx_w, dy_w = _rotate_2d(dx_b, dy_b, theta)

  pose[0] += dx_w
  pose[1] += dy_w
  pose[2] = _wrap_angle(theta + dtheta)
  return pose.copy()


def send_motion(vx, vy, omega, min_pwm=60, zero_tol=1e-6):
  """機体速度指令をPWMへ変換して送信する。"""
  p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)

  if abs(vx) <= zero_tol and abs(vy) <= zero_tol and abs(omega) <= zero_tol:
    pwms = [0, 0, 0]
  else:
    pwms = []
    for p in (p1, p2, p3):
      if abs(p) <= zero_tol:
        pwms.append(0)
      else:
        sign = 1 if p > 0 else -1
        pwms.append(sign * max(abs(p), min_pwm))

  p1, p2, p3 = pwms
  comm.send_command(f"{p1},{p2},{p3}\n")

def _apply_deadband_and_stall_guard(
    cmd, error, tol, min_cmd, max_cmd, stall_count, stall_limit=15
):
  """不感帯・静止摩擦での張り付きを緩和するコマンド補正。"""
  abs_err = abs(error)
  if abs_err <= tol:
    return 0.0

  # 許容誤差の1.5倍以内かつ停滞が続く場合は、過補正を避けて停止寄りにする
  if abs_err <= tol * 1.5 and stall_count >= stall_limit:
    return 0.0

  sign = 1.0 if error > 0 else -1.0
  mag = abs(cmd)
  if mag < min_cmd:
    mag = min_cmd if stall_count >= 3 else min_cmd * 0.7
  return sign * min(mag, max_cmd)


def apply_deadband_and_min_pwm(err, pwm, tol=0.02, min_pwm=60, max_pwm=255):
  if abs(err) <= tol:
    return 0
  sign = 1 if pwm >= 0 else -1
  mag = max(abs(pwm), min_pwm)
  mag = min(mag, max_pwm)
  return sign * mag


def move_straight_relative(target_distance_m, speed=None, timeout_s=const.MOVE_TIMEOUT_S):
  """順運動学で積算した機体前後変位をもとに相対直進する。"""
  prev_encs = comm.get_encoders()
  if not prev_encs:
    print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
    return

  max_speed = abs(const.POSE_MAX_V if speed is None else speed)
  kp = getattr(const, "MOVE_KP", 1.5)
  min_speed = getattr(const, "MOVE_MIN_SPEED", 0.15)
  pos_tol = getattr(const, "MOVE_POS_TOL", 0.015)
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  moved_x = 0.0
  stable_count = 0
  stall_count = 0
  last_progress_x = 0.0
  none_count = 0
  start_t = time.monotonic()
  last_log_t = start_t

  print(
      f"-> 相対直進開始 (FK): 目標 {target_distance_m:.3f} m "
      f"(timeout={timeout_s:.1f}s)"
  )

  try:
    while True:
      now = time.monotonic()
      if now - start_t > timeout_s:
        print(
            f"  [タイムアウト] moved_x={moved_x:.3f} m / "
            f"目標={target_distance_m:.3f} m"
        )
        break

      encs = comm.get_encoders()
      if not encs:
        none_count += 1
        if none_count >= 20:
          print("  [警告] エンコーダ取得が連続失敗したため中断します。")
          break
        time.sleep(dt)
        continue
      none_count = 0

      update_odometry(encs, prev_encs)
      ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
      prev_encs = encs

      dx_phys, dy_phys, _ = omni_forward_kinematics(ds1, ds2, ds3)
      dx_b, _ = _rotate_2d(dx_phys, dy_phys, _front_offset_rad)
      moved_x += dx_b

      if abs(moved_x - last_progress_x) < 0.002:
        stall_count += 1
      else:
        stall_count = 0
        last_progress_x = moved_x

      error = target_distance_m - moved_x
      if abs(error) <= pos_tol:
        stable_count += 1
        send_motion(0.0, 0.0, 0.0)
        if stable_count >= 3:
          print(f"  [到達] 実測積算: {moved_x:.3f} m")
          break
        time.sleep(dt)
        continue

      stable_count = 0
      v_cmd = _apply_deadband_and_stall_guard(
          error * kp, error, pos_tol, min_speed, max_speed, stall_count
      )

      if now - last_log_t >= 0.4:
        print(
            f"  [DBG] moved={moved_x:.3f} err={error:+.3f} "
            f"v={v_cmd:+.2f} stall={stall_count}"
        )
        last_log_t = now

      send_motion(v_cmd, 0.0, 0.0)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 停止しました。")


def rotate_relative(target_angle_deg, speed=None, timeout_s=const.ROTATE_TIMEOUT_S):
  """順運動学で積算した機体回転角をもとにその場旋回する（ラップせず積算）。"""
  prev_encs = comm.get_encoders()
  if not prev_encs:
    print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
    return

  max_w = abs(const.POSE_MAX_W if speed is None else speed)
  kp = getattr(const, "ROT_KP", 1.8)
  min_w = getattr(const, "ROT_MIN_OMEGA", 0.20)
  ang_tol = getattr(const, "ROT_ANG_TOL_RAD", math.radians(3.0))
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  target_rad = math.radians(target_angle_deg)
  moved_theta = 0.0
  stable_count = 0
  stall_count = 0
  last_progress_theta = 0.0
  none_count = 0
  start_t = time.monotonic()
  last_log_t = start_t

  print(
      f"-> 相対旋回開始 (FK): 目標 {target_angle_deg:.1f} deg "
      f"(timeout={timeout_s:.1f}s)"
  )

  try:
    while True:
      now = time.monotonic()
      if now - start_t > timeout_s:
        print(
            f"  [タイムアウト] moved_theta={math.degrees(moved_theta):.1f} deg / "
            f"目標={target_angle_deg:.1f} deg"
        )
        break

      encs = comm.get_encoders()
      if not encs:
        none_count += 1
        if none_count >= 20:
          print("  [警告] エンコーダ取得が連続失敗したため中断します。")
          break
        time.sleep(dt)
        continue
      none_count = 0

      update_odometry(encs, prev_encs)
      ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
      prev_encs = encs

      _, _, dtheta = omni_forward_kinematics(ds1, ds2, ds3)
      moved_theta += dtheta

      if abs(moved_theta - last_progress_theta) < math.radians(0.5):
        stall_count += 1
      else:
        stall_count = 0
        last_progress_theta = moved_theta

      error = target_rad - moved_theta
      if abs(error) <= ang_tol:
        stable_count += 1
        send_motion(0.0, 0.0, 0.0)
        if stable_count >= 5:
          print(f"  [到達] 実測積算: {math.degrees(moved_theta):.1f} deg")
          break
        time.sleep(dt)
        continue

      stable_count = 0
      w_cmd = _apply_deadband_and_stall_guard(
          error * kp, error, ang_tol, min_w, max_w, stall_count
      )

      if now - last_log_t >= 0.4:
        print(
            f"  [DBG] deg={math.degrees(moved_theta):.1f} err={math.degrees(error):+.1f} "
            f"w={w_cmd:+.2f} stall={stall_count}"
        )
        last_log_t = now

      send_motion(0.0, 0.0, w_cmd)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 旋回を停止しました。")


def move_to_pose(
    target_x,
    target_y,
    target_theta_deg=0.0,
    max_v=None,
    max_w=None,
    timeout_s=const.POSE_TIMEOUT_S,
):
  """ワールド座標系 (X, Y, theta) 上の目標姿勢へ移動する。"""
  prev_encs = comm.get_encoders()
  if not prev_encs:
    print("  [エラー] 初期エンコーダ取得に失敗しました。")
    return

  max_v = const.POSE_MAX_V if max_v is None else abs(max_v)
  max_w = const.POSE_MAX_W if max_w is None else abs(max_w)
  kp_xy = getattr(const, "POSE_KP_XY", 1.2)
  kp_theta = getattr(const, "POSE_KP_THETA", 1.8)
  pos_tol = getattr(const, "POSE_POS_TOL", 0.025)
  ang_tol = getattr(const, "POSE_ANG_TOL_RAD", math.radians(4.0))
  min_v = getattr(const, "MOVE_MIN_SPEED", 0.15)
  min_w = getattr(const, "ROT_MIN_OMEGA", 0.20)
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  target_theta = math.radians(target_theta_deg)
  stable_count = 0
  stall_count = 0
  last_pose = pose.copy()
  none_count = 0
  start_t = time.monotonic()
  last_log_t = start_t

  print(
      f"-> 絶対位置制御開始: ({target_x:.2f}, {target_y:.2f}, {target_theta_deg:.1f} deg) "
      f"(timeout={timeout_s:.1f}s)"
  )

  try:
    while True:
      now = time.monotonic()
      if now - start_t > timeout_s:
        print(
            f"  [タイムアウト] pose=({pose[0]:.3f}, {pose[1]:.3f}, "
            f"{math.degrees(pose[2]):.1f} deg)"
        )
        break

      encs = comm.get_encoders()
      if not encs:
        none_count += 1
        if none_count >= 20:
          print("  [警告] エンコーダ取得が連続失敗したため中断します。")
          break
        time.sleep(dt)
        continue
      none_count = 0

      x, y, theta = update_odometry(encs, prev_encs)
      prev_encs = encs

      if (
          math.hypot(x - last_pose[0], y - last_pose[1]) < 0.003
          and abs(_wrap_angle(theta - last_pose[2])) < math.radians(0.8)
      ):
        stall_count += 1
      else:
        stall_count = 0
        last_pose = np.array([x, y, theta], dtype=float)

      err_x = target_x - x
      err_y = target_y - y
      err_theta = _wrap_angle(target_theta - theta)
      dist_err = math.hypot(err_x, err_y)

      if dist_err <= pos_tol and abs(err_theta) <= ang_tol:
        stable_count += 1
        send_motion(0.0, 0.0, 0.0)
        if stable_count >= 5:
          print(
              f"  [到達] pose=({x:.3f}, {y:.3f}, {math.degrees(theta):.1f} deg)"
          )
          break
        time.sleep(dt)
        continue

      stable_count = 0

      c, s = math.cos(theta), math.sin(theta)
      vx = kp_xy * (c * err_x + s * err_y)
      vy = kp_xy * (-s * err_x + c * err_y)
      omega = kp_theta * err_theta

      # 並進の不感帯補正（方向比率を維持）
      v_norm = math.hypot(vx, vy)
      if dist_err > pos_tol:
        if v_norm < min_v and not (dist_err <= pos_tol * 1.5 and stall_count >= 15):
          scale = (min_v if stall_count >= 3 else min_v * 0.7) / max(v_norm, 1e-9)
          vx *= scale
          vy *= scale
          v_norm = math.hypot(vx, vy)
        if v_norm > max_v and v_norm > 1e-9:
          scale = max_v / v_norm
          vx *= scale
          vy *= scale
      else:
        vx, vy = 0.0, 0.0

      # 回転の不感帯補正
      if abs(err_theta) > ang_tol:
        omega = _apply_deadband_and_stall_guard(
            omega, err_theta, ang_tol, min_w, max_w, stall_count
        )
      else:
        omega = 0.0

      if now - last_log_t >= 0.4:
        print(
            f"  [DBG] pose=({x:.2f},{y:.2f},{math.degrees(theta):.1f}°) "
            f"dist={dist_err:.3f} dth={math.degrees(err_theta):+.1f}° stall={stall_count}"
        )
        last_log_t = now

      send_motion(vx, vy, omega)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 停止しました。")
