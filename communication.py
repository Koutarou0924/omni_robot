import time
import serial
import constants as const

ser = None  # グローバル変数としてシリアルオブジェクトを保持

#--- Teensyとのシリアル通信を確立する関数 ---
def serial_connect():
    global ser
    try:
        ser = serial.Serial(const.PORT, const.BAUD_RATE, timeout=0.1)
        time.sleep(2)  # Teensyの再起動待ち
        print(f"Connected to Teensy on {const.PORT}")
    except Exception as e:
        print(f"Failed to connect: {e}")
        print("--> 実機が見つからないため、【シミュレーションモード】で起動します。")
        const.SIMULATION_MODE = True

#--- Teensyからエンコーダ値を取得する関数 ---
def get_encoders():
  if const.SIMULATION_MODE:
    # シミュレーションモードでは、擬似的なエンコーダ値を返す
    return const.sim_encoders[0], const.sim_encoders[1], const.sim_encoders[2]
  
  global ser
  try:
    ser.write(b"ENC\n")
    time.sleep(0.02)
    start_time = time.time()
    while time.time() - start_time < 0.2:
      if ser.in_waiting > 0:
        line = ser.readline().decode("utf-8").strip()
        if line.startswith("ENC_DATA:"):
          parts = line.replace("ENC_DATA:", "").split(",")
          if len(parts) >= 3:
            return int(parts[3]), int(parts[4]), int(parts[5])
      time.sleep(0.01)
  except (serial.SerialException, OSError):
    print("\n[警告] エンコーダ取得時に通信エラーが発生しました。")
    reconnect_serial()
  return None

#--- Teensyとのシリアル通信が切断された場合の再接続処理 ---
def reconnect_serial():
  global ser
  try:
    ser.close()
  except:
    pass

  while True:
    try:
      time.sleep(1)
      ser = serial.Serial(const.PORT, const.BAUD_RATE, timeout=0.1)
      time.sleep(2)  # Teensyの再起動待ち
      print("[復旧成功] Teensyとの再接続に成功しました！\n")
      break
    except:
      print(".", end="", flush=True)

#--- Teensyからの応答を読み取る関数 ---
def read_serial_response():
  while ser.in_waiting > 0:
    line = ser.readline().decode("utf-8").strip()
    if line:
      print(f"    Teensy -> {line}")

#--- Teensyにコマンドを送信する関数 ---
def send_command(command):
  if const.SIMULATION_MODE:
    print(f"  [シミュレーション] コマンド送信: {command}")
    return

  global ser
  try:
    ser.write(command.encode("utf-8"))
    time.sleep(0.02)
    read_serial_response()
  except (serial.SerialException, OSError) as e:
    print(f"\n[警告] コマンド送信時に通信エラーが発生しました: {e}")
    reconnect_serial()

#--- Teensyとのシリアル通信を閉じる関数 ---
def serial_close():
  global ser
  try:
    ser.close()
  except:
    pass