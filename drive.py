import math
import time
import serial
import constants as const
import communication as comm
import main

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
    if const.SIMULATION_MODE:
        # シミュレーションモードでは、エンコーダ値を擬似的に更新する
        p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)
        const.sim_encoders[0] += p1
        const.sim_encoders[1] += p2
        const.sim_encoders[2] += p3
        print(f"  [シミュレーション] vx={vx}, vy={vy}, omega={omega} -> M1:{const.sim_encoders[0]}, M2:{const.sim_encoders[1]}, M3:{const.sim_encoders[2]}")
        return

    global ser
    p1, p2, p3 = omni_inverse_kinematics(vx, vy, omega)
    command = f"{p1},{p2},{p3}\n"

    try:
        main.ser.write(command.encode("utf-8"))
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


#--- 相対位置制御でその場旋回する関数 ---
def rotate_relative(target_angle_deg, speed=0.4):
    """
    指定した角度（度）だけその場で回転する相対位置制御
    target_angle_deg: 正なら右回り、負なら左回り
    """
    # 【要調整】1度あたりに必要なおおよそのパルス数（実機の大きさやタイヤ配置により変わります）
    # まずは適当な値（例: 2.0）でテストし、実際に何度回るか測って調整します
    DEG_TO_PULSE = 2.0 
    
    target_pulses = int(abs(target_angle_deg) * DEG_TO_PULSE)
    is_clockwise = target_angle_deg > 0  # 正なら右回り、負なら左回り
    
    encs_start = comm.get_encoders()
    if not encs_start:
        print("  [エラー] スタート時のエンコーダ取得に失敗しました。")
        return
        
    start_p1, start_p2, start_p3 = encs_start
    Kp = 0.0015       # P制御ゲイン
    MIN_SPEED = 0.18  # 最低速度
    
    print(f"-> 旋回開始: {target_angle_deg} 度 (目標パルス差: {target_pulses})")
    
    while True:
        encs_current = comm.get_encoders()
        if not encs_current:
            continue
            
        current_p1, current_p2, current_p3 = encs_current
        
        # 旋回時は3輪すべてが回転するため、それぞれの変化量の平均を「回転の進捗」とする
        # （※直進のときと同様に、実際のモーターの増減傾向に合わせて符号やabsを調整してください）
        d1 = abs(current_p1 - start_p1)
        d2 = abs(current_p2 - start_p2)
        d3 = abs(current_p3 - start_p3)
        current_progress = (d1 + d2 + d3) / 3.0
        
        error = target_pulses - current_progress
        
        # 目標パルスに到達したら終了
        if abs(error) <= 5:
            print("  [到達] 目標角度に到達しました。")
            break
            
        v_cmd = error * Kp
        
        # 不感帯対策
        if abs(v_cmd) < MIN_SPEED:
            if abs(error) > 15:
                v_cmd = MIN_SPEED
            else:
                pass
                
        v_cmd = max(min(v_cmd, speed), -speed)
        
        # 旋回指令では vx=0, vy=0 にし、omega に回転方向の速度を与える
        omega_cmd = v_cmd if is_clockwise else -v_cmd
        
        # 旋回指令を送信 (vx=0, vy=0, omega)
        send_motion(0.0, 0.0, omega_cmd)
        time.sleep(0.03)
        
    # 停止指令
    send_motion(0.0, 0.0, 0.0)
    print("  [完了] 旋回を停止しました。")