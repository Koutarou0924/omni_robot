import math
import constants as const
import communication as comm
import drive

KEY_VELOCITIES = {
    "w": (0.5, 0.0, 0.0),    # 前進
    "s": (-0.5, 0.0, 0.0),   # 後退
    "a": (0.0, 0.5, 0.0),    # 左平行移動
    "d": (0.0, -0.5, 0.0),   # 右平行移動
    "z": (0.0, 0.0, 0.5),    # 左旋回
    "c": (0.0, 0.0, -0.5),   # 右旋回
    "x": (0.0, 0.0, 0.0),    # 停止
}


def display_menu(front_offset_deg=None):
  offset_text = (
      f" (現在: {front_offset_deg:.1f} deg)"
      if front_offset_deg is not None
      else ""
  )
  print("\n=== 3輪オムニ制御メニュー ===")
  print("  w/s/a/d         : 前後・左右平行移動")
  print("  z/c             : 左/右旋回")
  print("  x               : 停止")
  print("  m,<dist>        : 相対直進 [m]（例: m,0.5）")
  print("  r,<deg>         : 相対旋回 [deg]（例: r,90）")
  print("  g,<x>,<y>,<deg> : 絶対位置制御（例: g,1.0,0.5,0）")
  print("  vx,vy,w         : 速度直接指定（例: 0.3,0,0）")
  print(f"  front           : 正面オフセット表示{offset_text}")
  print("  front,<deg>[,reset] : 正面オフセット変更（例: front,180,reset）")
  print("  enc             : 6エンコーダ値表示")
  print("  pose            : 現在の推定姿勢 (X, Y, theta) 表示")
  print("  reset           : 推定姿勢を (0, 0, 0) にリセット")
  print("  help / ? / menu : このメニューを再表示")
  print("  q / quit        : 終了")


def handle_command(raw: str) -> bool:
  cmd = raw.strip()
  if not cmd:
    return True

  lower = cmd.lower()
  if lower in ("q", "quit"):
    return False

  if lower in KEY_VELOCITIES:
    vx, vy, omega = KEY_VELOCITIES[lower]
    drive.send_motion(vx, vy, omega)
    return True

  if lower == "enc":
    encs = comm.get_encoders()
    if encs:
      print(f"  [ENC 6軸] {encs}")
    else:
      print("  [警告] エンコーダ取得に失敗しました。")
    return True

  if lower == "pose":
    x, y, theta = drive.pose
    print(f"  [POSE] x={x:.3f} m, y={y:.3f} m, theta={math.degrees(theta):.1f} deg")
    return True

  if lower == "reset":
    drive.reset_pose(0.0, 0.0, 0.0)
    print("  [RESET] 推定姿勢を (0.000, 0.000, 0.0 deg) にリセットしました。")
    return True

  if lower == "front":
    print(f"  [FRONT] 現在の正面オフセット: {drive.get_front_offset_deg():.1f} deg")
    return True

  if lower in ("help", "?", "menu"):
    display_menu(drive.get_front_offset_deg())
    return True

  parts = [p.strip() for p in cmd.split(",")]

  if parts[0].lower() == "m" and len(parts) == 2:
    try:
      dist = float(parts[1])
      drive.move_straight_relative(dist)
    except ValueError:
      print("  [入力エラー] 形式は m,<距離> です。")
    return True

  if parts[0].lower() == "r" and len(parts) == 2:
    try:
      deg = float(parts[1])
      drive.rotate_relative(deg)
    except ValueError:
      print("  [入力エラー] 形式は r,<角度> です。")
    return True

  if parts[0].lower() == "g" and len(parts) in (3, 4):
    try:
      tx = float(parts[1])
      ty = float(parts[2])
      tdeg = float(parts[3]) if len(parts) == 4 else 0.0
      drive.move_to_pose(tx, ty, tdeg)
    except ValueError:
      print("  [入力エラー] 形式は g,<x>,<y>[,<deg>] です。")
    return True

  if parts[0].lower() == "front" and len(parts) in (2, 3):
      try:
        deg = float(parts[1])
        reset_flag = (len(parts) == 3 and parts[2].strip().lower() in ("1", "true", "reset"))
        drive.set_front_offset_deg(deg, reset_current_pose=reset_flag)
        print(f"  [FRONT] 正面オフセットを {deg:.1f} deg に変更しました。")
      except ValueError:
        print("  [入力エラー] 形式は front,<deg>[,reset] です。")
      return True

  if len(parts) == 3:
    try:
      vx, vy, omega = (float(p) for p in parts)
      drive.send_motion(vx, vy, omega)
    except ValueError:
      print("  [入力エラー] 不明なコマンドです。")
    return True

  print("  [入力エラー] 不明なコマンドです。")
  return True


def main():
  comm.serial_connect()
  display_menu()

  try:
    while True:
      raw = input("\nコマンド> ").strip()
      if not handle_command(raw):
        break
  except KeyboardInterrupt:
    print("\n中断されました。")
  finally:
    drive.send_motion(0.0, 0.0, 0.0)
    comm.serial_close()
    print("停止して通信を終了しました。")


if __name__ == "__main__":
  main()