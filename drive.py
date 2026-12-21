import math
import time
import numpy as np
import constants as const
import communication as comm

# ワールド座標系の現在姿勢 [x, y, theta(rad)]
pose = np.array([0.0, 0.0, 0.0], dtype=float)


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
  """(vx, vy, omega) -> (p1, p2, p3) PWM指令"""
  twist = np.array([vx, vy, omega], dtype=float)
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
  """エンコーダ差分からワールド座標系の pose [x, y, theta] を更新する。"""
  global pose
  ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
  dx_b, dy_b, dtheta = omni_forward_kinematics(ds1, ds2, ds3)

  theta = pose[2]
  c, s = math.cos(theta), math.sin(theta)
  dx_w = c * dx_b - s * dy_b
  dy_w = s * dx_b + c * dy_b

  pose[0] += dx_w
  pose[1] += dy_w
  pose[2] = _wrap_angle(theta + dtheta)
  return pose.copy()


def send_motion(vx, vy, omega):
  """機体速度指令をPWMへ変換して送信する。"""
  p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)
  comm.send_command(f"{p1},{p2},{p3}\n")


def move_straight_relative(target_distance_m, speed=None):
  """順運動学で積算した機体前後変位をもとに相対直進する。"""
  prev_encs = comm.get_encoders()
  if not prev_encs:
    print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
    return

  max_speed = abs(const.POSE_MAX_V if speed is None else speed)
  kp = getattr(const, "MOVE_KP", 1.5)
  min_speed = getattr(const, "MOVE_MIN_SPEED", 0.15)
  pos_tol = getattr(const, "MOVE_POS_TOL", 0.01)
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  moved_x = 0.0
  print(f"-> 相対直進開始 (FK): 目標 {target_distance_m:.3f} m")

  try:
    while True:
      encs = comm.get_encoders()
      if not encs:
        continue

      update_odometry(encs, prev_encs)
      ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
      prev_encs = encs

      dx_b, _, _ = omni_forward_kinematics(ds1, ds2, ds3)
      moved_x += dx_b

      error = target_distance_m - moved_x
      if abs(error) <= pos_tol:
        print(f"  [到達] 実測積算: {moved_x:.3f} m")
        break

      v_cmd = error * kp
      if abs(v_cmd) < min_speed and abs(error) > pos_tol * 2.0:
        v_cmd = min_speed if v_cmd > 0 else -min_speed
      v_cmd = max(min(v_cmd, max_speed), -max_speed)

      send_motion(v_cmd, 0.0, 0.0)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 停止しました。")


def rotate_relative(target_angle_deg, speed=None):
  """順運動学で積算した機体回転角をもとにその場旋回する。"""
  prev_encs = comm.get_encoders()
  if not prev_encs:
    print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
    return

  max_w = abs(const.POSE_MAX_W if speed is None else speed)
  kp = getattr(const, "ROT_KP", 1.8)
  min_w = getattr(const, "ROT_MIN_OMEGA", 0.20)
  ang_tol = getattr(const, "ROT_ANG_TOL_RAD", math.radians(2.0))
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  target_rad = math.radians(target_angle_deg)
  moved_theta = 0.0
  print(f"-> 相対旋回開始 (FK): 目標 {target_angle_deg:.1f} deg")

  try:
    while True:
      encs = comm.get_encoders()
      if not encs:
        continue

      update_odometry(encs, prev_encs)
      ds1, ds2, ds3 = _encs_to_wheel_displacements(encs, prev_encs)
      prev_encs = encs

      _, _, dtheta = omni_forward_kinematics(ds1, ds2, ds3)
      moved_theta = _wrap_angle(moved_theta + dtheta)

      error = _wrap_angle(target_rad - moved_theta)
      if abs(error) <= ang_tol:
        print(f"  [到達] 実測積算: {math.degrees(moved_theta):.1f} deg")
        break

      w_cmd = error * kp
      if abs(w_cmd) < min_w and abs(error) > ang_tol * 2.0:
        w_cmd = min_w if w_cmd > 0 else -min_w
      w_cmd = max(min(w_cmd, max_w), -max_w)

      send_motion(0.0, 0.0, w_cmd)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 旋回を停止しました。")


def move_to_pose(
    target_x, target_y, target_theta_deg=0.0, max_v=None, max_w=None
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
  pos_tol = getattr(const, "POSE_POS_TOL", 0.02)
  ang_tol = getattr(const, "POSE_ANG_TOL_RAD", math.radians(3.0))
  dt = getattr(const, "CTRL_LOOP_DT", 0.03)

  target_theta = math.radians(target_theta_deg)
  print(
      f"-> 絶対位置制御開始: ({target_x:.2f}, {target_y:.2f}, {target_theta_deg:.1f} deg)"
  )

  try:
    while True:
      encs = comm.get_encoders()
      if not encs:
        continue

      x, y, theta = update_odometry(encs, prev_encs)
      prev_encs = encs

      err_x = target_x - x
      err_y = target_y - y
      err_theta = _wrap_angle(target_theta - theta)

      dist_err = math.hypot(err_x, err_y)
      if dist_err <= pos_tol and abs(err_theta) <= ang_tol:
        print(
            f"  [到達] pose=({x:.3f}, {y:.3f}, {math.degrees(theta):.1f} deg)"
        )
        break

      c, s = math.cos(theta), math.sin(theta)
      vx = kp_xy * (c * err_x + s * err_y)
      vy = kp_xy * (-s * err_x + c * err_y)
      omega = kp_theta * err_theta

      v_norm = math.hypot(vx, vy)
      if v_norm > max_v and v_norm > 1e-9:
        scale = max_v / v_norm
        vx *= scale
        vy *= scale
      omega = max(min(omega, max_w), -max_w)

      send_motion(vx, vy, omega)
      time.sleep(dt)
  finally:
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 停止しました。")