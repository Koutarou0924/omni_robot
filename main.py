import time
import constants as const
import communication as comm
import drive

KEY_COMMANDS = {
    "w": ("前進", (1.0, 0.0, 0.0)),
    "s": ("後退", (-1.0, 0.0, 0.0)),
    "a": ("左平行移動", (0.0, -1.0, 0.0)),
    "d": ("右平行移動", (0.0, 1.0, 0.0)),
    "z": ("左回転", (0.0, 0.0, 1.0)),
    "c": ("右回転", (0.0, 0.0, -1.0)),
    "x": ("停止", (0.0, 0.0, 0.0)),
}


def display_menu():
  mode_label = "SIMULATION" if const.SIMULATION_MODE else "HARDWARE"
  print(f"\n=== 3輪オムニホイール 統合コントロールシステム [{mode_label}] ===")
  print("【操作方法の選び方】")
  print("  ・簡単キー入力: w(前), s(後), a(左), d(右), z(左回), c(右回), x(停止)")
  print("  ・相対移動: m,距離(m) / r,角度(deg)  (例: m,0.5 / r,90)")
  print("  ・速度数値入力: vx,vy,omega をカンマ区切りで入力 (例: 1.0,0.0,0.5)")
  print("  ・エンコーダ確認: 'enc' と入力")
  print("  ・終了: 'q' または 'quit'\n")


def print_encoders():
  encs = comm.get_encoders()
  if encs:
    print(f"  (Enc -> M1:{encs[0]} | M2:{encs[1]} | M3:{encs[2]})")
  else:
    print("  (Enc -> 応答がありませんでした。)")


def handle_command(raw_input: str) -> bool:
  """コマンドを1件処理する。終了なら False、継続なら True を返す。"""
  cmd = raw_input.strip().lower()
  if not cmd:
    return True

  if cmd in ("q", "quit"):
    print("モーターを停止して終了します。")
    return False

  if cmd == "enc":
    print_encoders()
    return True

  if cmd.startswith("m,"):
    parts = cmd.split(",")
    if len(parts) != 2:
      print("  [エラー] 形式が違います。例: m,0.5 （0.5メートル前進）")
      return True
    try:
      distance = float(parts[1])
    except ValueError:
      print("  [エラー] 距離は数値で指定してください。例: m,0.5")
      return True
    drive.move_straight_relative(distance)
    print_encoders()
    return True

  if cmd.startswith("r,"):
    parts = cmd.split(",")
    if len(parts) != 2:
      print("  [エラー] 形式が違います。例: r,90 （右に90度回転）")
      return True
    try:
      angle = float(parts[1])
    except ValueError:
      print("  [エラー] 角度は数値で指定してください。例: r,90")
      return True
    drive.rotate_relative(angle)
    print_encoders()
    return True

  if cmd in KEY_COMMANDS:
    label, (vx, vy, omega) = KEY_COMMANDS[cmd]
    print(f"-> {label}")
    drive.send_motion(vx, vy, omega)
    print_encoders()
    return True

  parts = cmd.split(",")
  if len(parts) == 3:
    try:
      vx, vy, omega = (float(p) for p in parts)
    except ValueError:
      print("  [エラー] 数値の変換に失敗しました。")
      return True
    print(f"-> 速度指定 (vx:{vx}, vy:{vy}, omega:{omega})")
    drive.send_motion(vx, vy, omega)
    print_encoders()
    return True

  print("  [エラー] 無効なコマンドか、形式が違います ('vx,vy,omega', 'm,dist', 'r,deg', 'enc')")
  return True


def main():
  comm.serial_connect()
  try:
    display_menu()
    while True:
      user_input = input("Command > ")
      if not handle_command(user_input):
        break
  except KeyboardInterrupt:
    print("\n割り込みを検知しました。")
  finally:
    try:
      drive.send_motion(0.0, 0.0, 0.0)
      time.sleep(0.1)
    except Exception as e:
      print(f"[警告] 停止指令の送信に失敗しました: {e}")

    if not const.SIMULATION_MODE:
      comm.serial_close()
    print("安全に終了しました。")


if __name__ == "__main__":
  main()