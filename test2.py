"""3輪オムニロボット 最小直進・オドメトリ単体スクリプト."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Sequence

import numpy as np

# ===== 機体・制御パラメータ（必要に応じてここだけ調整） =====
WHEEL_ANGLES_DEG = (90.0, 330.0, 210.0)
ROBOT_RADIUS_M = 0.20
FRONT_OFFSET_DEG = 180.0

WHEEL_PPR = 631.0  # 実効CPR/PPR
WHEEL_RADIUS_M = 0.05  # タイヤ半径 [m]
ENC_SIGNS = (1.0, 1.0, 1.0)  # 駆動輪3軸の符号補正

MOVE_KP = 1.5
MOVE_MIN_SPEED = 0.15
POSE_MAX_V = 0.60
MOVE_POS_TOL = 0.020
CTRL_LOOP_DT = 0.03
MOVE_TIMEOUT_S = 10.0

MIN_PWM = 60
MAX_PWM = 255
ZERO_TOL = 1e-6


@dataclass
class Pose2D:
  x: float = 0.0
  y: float = 0.0
  theta_rad: float = 0.0


def _rotate_2d(x: float, y: float, angle_rad: float) -> tuple[float, float]:
  c = math.cos(angle_rad)
  s = math.sin(angle_rad)
  return x * c - y * s, x * s + y * c


def _build_ik_fk() -> tuple[np.ndarray, np.ndarray]:
  angles = [math.radians(a) for a in WHEEL_ANGLES_DEG]
  ik = np.array(
      [[math.cos(a), math.sin(a), ROBOT_RADIUS_M] for a in angles],
      dtype=float,
  )
  fk = np.linalg.inv(ik)
  return ik, fk


_IK, _FK = _build_ik_fk()
_FRONT_OFFSET_RAD = math.radians(FRONT_OFFSET_DEG)


def omni_inverse_kinematics(
    vx: float, vy: float, omega: float
) -> tuple[float, float, float]:
  """機体速度指令 (vx, vy, omega) から各輪指令値へ変換（純粋関数）。"""
  wheels = _IK @ np.array([vx, vy, omega], dtype=float)
  return float(wheels[0]), float(wheels[1]), float(wheels[2])


def omni_forward_kinematics(
    ds1: float, ds2: float, ds3: float
) -> tuple[float, float, float]:
  """各輪変位 (ds1, ds2, ds3) から機体変位 (dx, dy, dtheta) を算出。"""
  dx, dy, dtheta = _FK @ np.array([ds1, ds2, ds3], dtype=float)
  return float(dx), float(dy), float(dtheta)


class CommAdapter:
  """Teensy 通信アダプタ（実機に合わせて send_command / get_encoders を実装）。"""

  def __init__(self) -> None:
    self._encs = [0, 0, 0, 0, 0, 0]

  def send_command(self, line: str) -> None:
    print(f"  [TX] {line.strip()}")

  def get_encoders(self) -> list[int] | None:
    return list(self._encs)


class OmniRunner:

  def __init__(self, comm: CommAdapter) -> None:
    self.comm = comm
    self.pose = Pose2D()
    self.prev_drive_encs: list[int] | None = None

  def reset_pose(self) -> None:
    self.pose = Pose2D()
    encs = self.comm.get_encoders()
    self.prev_drive_encs = list(encs[:3]) if encs and len(encs) >= 3 else None
    print("[RESET] 推定姿勢を (0.000, 0.000, 0.0 deg) にリセットしました。")

  def print_encoders(self) -> None:
    encs = self.comm.get_encoders()
    print(f"[ENC 6軸] {encs}")

  def print_pose(self) -> None:
    print(
        f"[POSE] x={self.pose.x:.3f} m, y={self.pose.y:.3f} m, "
        f"theta={math.degrees(self.pose.theta_rad):.1f} deg"
    )

  def _encs_to_wheel_displacements(
      self, encs: Sequence[int], prev_encs: Sequence[int]
  ) -> tuple[float, float, float]:
    mpp = (2.0 * math.pi * WHEEL_RADIUS_M) / WHEEL_PPR
    ds = []
    for i in range(3):
      delta = (encs[i] - prev_encs[i]) * ENC_SIGNS[i]
      ds.append(delta * mpp)
    return ds[0], ds[1], ds[2]

  def update_odometry(self, encs: Sequence[int]) -> tuple[float, float, float]:
    drive = list(encs[:3])
    if self.prev_drive_encs is None:
      self.prev_drive_encs = drive
      return 0.0, 0.0, 0.0

    ds1, ds2, ds3 = self._encs_to_wheel_displacements(
        drive, self.prev_drive_encs
    )
    self.prev_drive_encs = drive

    dx_phys, dy_phys, dtheta = omni_forward_kinematics(ds1, ds2, ds3)
    dx_b, dy_b = _rotate_2d(dx_phys, dy_phys, _FRONT_OFFSET_RAD)

    # 機体座標系変位をワールド座標へ積算
    wx, wy = _rotate_2d(dx_b, dy_b, self.pose.theta_rad)
    self.pose.x += wx
    self.pose.y += wy
    self.pose.theta_rad += dtheta
    return dx_b, dy_b, dtheta

  def send_motion(
      self,
      vx: float,
      vy: float,
      omega: float,
      min_pwm: int = MIN_PWM,
      max_pwm: int = MAX_PWM,
  ) -> None:
    """IK変換後〜送信直前でデッドバンド補償（min_pwm）を適用する。"""
    p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)

    if (
        abs(vx) <= ZERO_TOL
        and abs(vy) <= ZERO_TOL
        and abs(omega) <= ZERO_TOL
    ):
      pwms = [0, 0, 0]
    else:
      pwms = []
      for p in (p1, p2, p3):
        if abs(p) <= ZERO_TOL:
          pwms.append(0)
        else:
          sign = 1 if p > 0 else -1
          mag = min(max(int(round(abs(p))), min_pwm), max_pwm)
          pwms.append(sign * mag)

    self.comm.send_command(f"{pwms[0]},{pwms[1]},{pwms[2]}\n")

  @staticmethod
  def _command_speed(
      error: float, kp: float, min_speed: float, max_speed: float
  ) -> float:
    raw = error * kp
    if abs(raw) < min_speed:
      return math.copysign(min_speed, error)
    return max(-max_speed, min(max_speed, raw))

  def move_straight_relative(
      self,
      target_distance_m: float,
      speed: float | None = None,
      timeout_s: float = MOVE_TIMEOUT_S,
  ) -> None:
    start_encs = self.comm.get_encoders()
    if not start_encs or len(start_encs) < 3:
      print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
      return

    self.prev_drive_encs = list(start_encs[:3])
    max_speed = abs(POSE_MAX_V if speed is None else speed)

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

        encs = self.comm.get_encoders()
        if not encs or len(encs) < 3:
          none_count += 1
          if none_count >= 20:
            print("  [警告] エンコーダ取得が連続失敗したため中断します。")
            break
          time.sleep(CTRL_LOOP_DT)
          continue
        none_count = 0

        dx_b, _, _ = self.update_odometry(encs)
        moved_x += dx_b

        if abs(moved_x - last_progress_x) < 0.002:
          stall_count += 1
        else:
          stall_count = 0
          last_progress_x = moved_x

        error = target_distance_m - moved_x
        if abs(error) <= MOVE_POS_TOL:
          stable_count += 1
          self.send_motion(0.0, 0.0, 0.0)
          if stable_count >= 3:
            print(f"  [到達] 実測積算: {moved_x:.3f} m")
            break
          time.sleep(CTRL_LOOP_DT)
          continue

        stable_count = 0
        v_cmd = self._command_speed(error, MOVE_KP, MOVE_MIN_SPEED, max_speed)

        if now - last_log_t >= 0.4:
          print(
              f"  [DBG] moved={moved_x:.3f} err={error:+.3f} "
              f"v={v_cmd:+.2f} stall={stall_count}"
          )
          last_log_t = now

        self.send_motion(v_cmd, 0.0, 0.0)
        time.sleep(CTRL_LOOP_DT)
    finally:
      self.send_motion(0.0, 0.0, 0.0)
      print("  [完了] 停止しました。")

  def handle_command(self, line: str) -> bool:
    cmd = line.strip()
    if not cmd:
      return True
    if cmd in ("q", "quit", "exit"):
      return False
    if cmd == "reset":
      self.reset_pose()
    elif cmd == "enc":
      self.print_encoders()
    elif cmd == "pose":
      self.print_pose()
    elif cmd.startswith("m,"):
      try:
        dist = float(cmd.split(",", 1)[1])
        self.move_straight_relative(dist)
      except ValueError:
        print("  [エラー] 形式は m,0.5 のように指定してください。")
    else:
      print("  [案内] コマンド: reset / enc / pose / m,0.5 / quit")
    return True


def main() -> None:
  runner = OmniRunner(CommAdapter())
  print("コマンド: reset / enc / pose / m,0.5 / quit")
  while True:
    try:
      line = input("コマンド> ")
    except EOFError:
      break
    if not runner.handle_command(line):
      break


if __name__ == "__main__":
  main()