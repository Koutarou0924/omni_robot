import time
import serial
import constants as const
import main

#--- Teensyからエンコーダ値を取得する関数 ---
def get_encoders():
  if const.SIMULATION_MODE:
    # シミュレーションモードでは、擬似的なエンコーダ値を返す
    return const.sim_encoders[0], const.sim_encoders[1], const.sim_encoders[2]
  
  global ser
  try:
    main.ser.write(b"ENC\n")
    time.sleep(0.02)
    start_time = time.time()
    while time.time() - start_time < 0.2:
      if main.ser.in_waiting > 0:
        line = main.ser.readline().decode("utf-8").strip()
        if line.startswith("ENC_DATA:"):
          parts = line.replace("ENC_DATA:", "").split(",")
          if len(parts) == 3:
            return int(parts[0]), int(parts[1]), int(parts[2])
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
  while main.ser.in_waiting > 0:
    line = main.ser.readline().decode("utf-8").strip()
    if line:
      print(f"    Teensy -> {line}")