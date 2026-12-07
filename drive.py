import math
import time
import serial
import constants as const
import communication as comm

#--- オムニホイールの逆運動学計算 ---
def omni_inverse_kinematics(vx, vy, omega):
  v1 = vx * math.cos(const.WHEEL_ANGLES[0]) + vy * math.sin(const.WHEEL_ANGLES[0]) + const.ROBOT_RADIUS * omega
  v2 = vx * math.cos(const.WHEEL_ANGLES[1]) + vy * math.sin(const.WHEEL_ANGLES[1]) + const.ROBOT_RADIUS * omega
  v3 = vx * math.cos(const.WHEEL_ANGLES[2]) + vy * math.sin(const.WHEEL_ANGLES[2]) + const.ROBOT_RADIUS * omega

  max_v = max(abs(v1), abs(v2), abs(v3), 1.0)
  
  p1 = int((v1 / max_v) * const.SCALE)
  p2 = int((v2 / max_v) * const.SCALE)
  p3 = int((v3 / max_v) * const.SCALE)

  return p1, p2, p3


#--- Teensyに速度指令を送信する関数 ---
def send_motion(vx, vy, omega):
  global ser
  p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)
  command = f"{p1},{p2},{p3}\n"

  try:
    ser.write(command.encode("utf-8"))
    time.sleep(0.02)
    comm.read_serial_response()
  except (serial.SerialException, OSError) as e:
    print(f"\n[警告] 通信が切断されました: {e}")
    print("再接続を試みています...")
    comm.reconnect_serial()


#--- 相対位置制御で直進する関数 ---
def move_straight_relative(target_distance_m, speed=1):
    target_pulses = int(target_distance_m / const.DIST_PER_PULSE)
    
    encs_start = comm.get_encoders()
    if not encs_start:
        print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
        return
        
    start_p1, start_p2, start_p3 = encs_start
    Kp = 0.0015
    MIN_SPEED = 1  # 最低速度（これ以下ではモーターがうなる場合、調整）
    
    print(f"-> 相対移動開始: {target_distance_m} m (目標パルス差: {target_pulses})")
    
    while True:
        encs_current = comm.get_encoders()
        if not encs_current:
            continue
            
        current_p1, current_p2, current_p3 = encs_current
        
        # --- ロボットの実際の動きに合わせた差分計算 ---
        # スタート時からの変化量を求める
        d1 = current_p1 - start_p1
        d2 = current_p2 - start_p2
        d3 = current_p3 - start_p3
        
        forward_progress = (abs(d2) + abs(d3)) / 2.0 
        
        error = target_pulses - forward_progress
        
        # 【重要】目標に十分近づいたら、そこで即座に終了して停止
        if abs(error) <= 5:
            print("  [到達] 目標パルスに到達しました。")
            break
            
        # P制御による速度指令計算
        v_cmd = error * Kp
        
        # 速度の最大・最小制限
        # ※目標付近（誤差が小さいとき）は、最低速度に張り付かせず、そのまま小さな値にして自然に減速させる
        if abs(v_cmd) < MIN_SPEED:
            # ただし、遠く離れているのに動かない現象を防ぐため、誤差がある程度ある時だけ最低速度を適用
            if abs(error) > 15:
                v_cmd = MIN_SPEED if v_cmd > 0 else -MIN_SPEED
            else:
                # 目標間近では極低速を許容（あるいはそのまま出力）
                pass
                
        v_cmd = max(min(v_cmd, speed), -speed)
        
        # 直進指令を送信
        send_motion(v_cmd, 0.0, 0.0)
        time.sleep(0.03)
        
    # 完全に停止する指令を送る
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 停止しました。")