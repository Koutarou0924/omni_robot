import time
import serial
import constants as const

ser = None  # グローバル変数としてシリアルオブジェクトを保持


# --- Teensyとのシリアル通信を確立する関数 ---
def serial_connect():
  global ser
  if const.SIMULATION_MODE:
    print("--> 【シミュレーションモード】で起動します。")
    return

  timeout = getattr(const, "SERIAL_TIMEOUT", 0.1)
  try:
    ser = serial.Serial(const.PORT, const.BAUD_RATE, timeout=timeout)
    time.sleep(2)  # Teensyの再起動待ち
    ser.reset_input_buffer()
    print(f"Connected to Teensy on {const.PORT}")
  except Exception as e:
    print(f"Failed to connect: {e}")
    print("--> 実機が見つからないため、【シミュレーションモード】で起動します。")
    const.SIMULATION_MODE = True
    ser = None


# --- Teensyからエンコーダ値を取得する関数 ---
def get_encoders():
  expected_len = getattr(const, "NUM_ENCODERS", 6)

  if const.SIMULATION_MODE:
    sim = getattr(const, "sim_encoders", [0] * expected_len)
    if len(sim) >= expected_len:
      return list(sim[:expected_len])
    return list(sim) + [0] * (expected_len - len(sim))

  global ser
  if ser is None or not ser.is_open:
    return None

  try:
    ser.reset_input_buffer()
    ser.write(b"ENC\n")
    time.sleep(0.02)
    start_time = time.time()
    while time.time() - start_time < 0.2:
      if ser.in_waiting > 0:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line.startswith("ENC_DATA:"):
          parts = [p.strip() for p in line.removeprefix("ENC_DATA:").split(",")]
          if len(parts) >= expected_len:
            try:
              return [int(p) for p in parts[:expected_len]]
            except ValueError:
              return None
      time.sleep(0.01)
  except (serial.SerialException, OSError):
    print("\n[警告] エンコーダ取得時に通信エラーが発生しました。")
    reconnect_serial()
  return None


# --- Teensyとのシリアル通信が切断された場合の再接続処理 ---
def reconnect_serial():
  global ser
  try:
    if ser is not None:
      ser.close()
  except Exception:
    pass
  ser = None

  timeout = getattr(const, "SERIAL_TIMEOUT", 0.1)
  while True:
    try:
      time.sleep(1)
      ser = serial.Serial(const.PORT, const.BAUD_RATE, timeout=timeout)
      time.sleep(2)  # Teensyの再起動待ち
      ser.reset_input_buffer()
      print("[復旧成功] Teensyとの再接続に成功しました！\n")
      break
    except Exception:
      print(".", end="", flush=True)


# --- Teensyからの応答を読み取る関数 ---
def read_serial_response():
  global ser
  if ser is None or not ser.is_open:
    return
  while ser.in_waiting > 0:
    line = ser.readline().decode("utf-8", errors="replace").strip()
    if line:
      print(f"    Teensy -> {line}")


# --- Teensyにコマンドを送信する関数 ---
def send_command(command):
  payload = command if command.endswith("\n") else command + "\n"

  if const.SIMULATION_MODE:
    print(f"  [シミュレーション] コマンド送信: {payload.strip()}")
    return

  global ser
  if ser is None or not ser.is_open:
    print("  [警告] シリアルポートが開いていません。")
    return

  try:
    ser.write(payload.encode("utf-8"))
    time.sleep(0.02)
    read_serial_response()
  except (serial.SerialException, OSError) as e:
    print(f"\n[警告] コマンド送信時に通信エラーが発生しました: {e}")
    reconnect_serial()


# --- Teensyとのシリアル通信を閉じる関数 ---
def serial_close():
  global ser
  try:
    if ser is not None:
      ser.close()
  except Exception:
    pass
  ser = None