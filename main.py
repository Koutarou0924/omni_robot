import time
import serial
import constants as const
import communication as comm
import drive


# Teensyとのシリアル通信を確立
try:
  ser = serial.Serial(const.PORT, const.BAUD_RATE, timeout=0.1)
  time.sleep(2)
  print(f"Connected to Teensy on {const.PORT}")
except Exception as e:
  print(f"Failed to connect: {e}")
  print("--> 実機が見つからないため、【シミュレーションモード】で起動します。")
  const.SIMULATION_MODE = True


#--- メインループ ---
def main():
  try:
    print("\n=== 3輪オムニホイール 統合コントロールシステム ===")
    print("【操作方法の選び方】")
    print("  ・簡単キー入力: w(前), s(後), a(左), d(右), z(左回), c(右回), x(停止)")
    print("  ・速度数値入力: vx,vy,omega をカンマ区切りで入力 (例: 1.0, 0.0, 0.5)")
    print("  ・エンコーダ確認: 'enc' と入力")
    print("  ・終了: 'q' または 'quit'\n")

    while True:
      user_input = input("Command > ").strip().lower()

      if user_input in ["q", "quit"]:
        print("モーターを停止して終了します。")
        break

      if user_input == "enc":
        encs = comm.get_encoders()
        if encs:
          print(f"  [Encoder] M1: {encs[0]} | M2: {encs[1]} | M3: {encs[2]}")
        else:
          print("  [Encoder] 応答がありませんでした。")
        continue

      if not user_input:
        continue
      
      # 例: "m,0.5" と入力されたら 0.5メートル前進
      # 例: "m,-0.3" と入力されたら 0.3メートル後退
      if user_input.startswith("m,"):
        try:
          parts = user_input.split(",")
          distance = float(parts[1])
          drive.move_straight_relative(distance)
        except (IndexError, ValueError):
          print("  [エラー] 形式が違います。例: m,0.5 （0.5メートル前進）")
        continue

      # 例: "r,90" と入力されたら右に90度回転
      # 例: "r,-90" と入力されたら左に90度回転
      if user_input.startswith("r,"):
        try:
          parts = user_input.split(",")
          angle = float(parts[1])
          drive.rotate_relative(angle)
        except (IndexError, ValueError):
          print("  [エラー] 形式が違います。例: r,90 （右に90度回転）")
        continue
        
      # キー入力ショートカットの処理
      if user_input == "w":
        print("-> 前進")
        drive.send_motion(1.0, 0.0, 0.0)
      elif user_input == "s":
        print("-> 後退")
        drive.send_motion(-1.0, 0.0, 0.0)
      elif user_input == "a":
        print("-> 左平行移動")
        drive.send_motion(0.0, -1.0, 0.0)
      elif user_input == "d":
        print("-> 右平行移動")
        drive.send_motion(0.0, 1.0, 0.0)
      elif user_input == "z":
        print("-> 左回転")
        drive.send_motion(0.0, 0.0, 1.0)
      elif user_input == "c":
        print("-> 右回転")
        drive.send_motion(0.0, 0.0, -1.0)
      elif user_input == "x":
        print("-> 停止")
        drive.send_motion(0.0, 0.0, 0.0)
      else:
        # カンマ区切りの数値入力 (vx, vy, omega) の処理を試みる
        try:
          parts = user_input.split(",")
          if len(parts) == 3:
            vx = float(parts[0])
            vy = float(parts[1])
            omega = float(parts[2])
            print(f"-> 速度指定 (vx:{vx}, vy:{vy}, omega:{omega})")
            drive.send_motion(vx, vy, omega)
          else:
            print(
                "  [エラー] 無効なコマンドか、形式が違います ('vx,vy,omega'"
                " または 'enc')"
            )
        except ValueError:
          print("  [エラー] 数値の変換に失敗しました。")

      # 操作の直後にエンコーダの値も自動で一回取得して表示してみる
      encs = comm.get_encoders()
      if encs:
        print(f"  (Enc -> M1:{encs[0]}, M2:{encs[1]}, M3:{encs[2]})")

  except KeyboardInterrupt:
    pass
  finally:
    drive.send_motion(0.0, 0.0, 0.0)
    time.sleep(0.1)

    if not const.SIMULATION_MODE:
      ser.close()
      print("\n安全に終了しました。")

if __name__ == "__main__":
  main()
