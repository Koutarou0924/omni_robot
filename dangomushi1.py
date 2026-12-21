import math
import time
import serial
from gpiozero import DistanceSensor
 
# ==========================================================
# 実機合わせ用パラメータ（ここを微調整して確認）
# ==========================================================
SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
 
THRESH_M = 0.30          # 30 cm 以内で反応
TURN_45_SEC = 0.60       # 45度旋回にかかる時間 [秒]（実機で要調整）
COOLDOWN_SEC = 0.40      # 旋回直後の連続反応防止
 
# 直進時のPWM (M1, M2, M3) ※実機で前に進む符号・強さに調整
FORWARD_PWM_VEC = (0, -100, 100)
 
# 旋回時のベースPWM（M2を反時計回り=+, M3を時計回り=-）
# 逆方向に回る場合は符号を反転してください
TURN_BASE_PWM = 90
 
 
def make_turn_pwm(turn_dir: int, pwm: int = TURN_BASE_PWM):
    """
    turn_dir: +1（左/CCW）, -1（右/CW）
    実機確認: M2がCCW(+), M3がCW(-)でSensor3側へ旋回する前提
    """
    p1 = 0
    p2 = turn_dir * pwm
    p3 = -turn_dir * pwm
    return p1, p2, p3
 
 
def send_pwm(ser: serial.Serial, p1: int, p2: int, p3: int):
    cmd = f"{p1},{p2},{p3}\n"
    ser.write(cmd.encode("ascii"))
 
 
def read_hcsr04_sequential(sensors: list[DistanceSensor], wait_s: float = 0.04):
    dists = []
    for s in sensors:
        dists.append(s.distance)
        time.sleep(wait_s)
    return dists
 
 
def main():
    # 配線表どおり (echo, trigger)
    s1 = DistanceSensor(echo=27, trigger=17, max_distance=4.0)  # Sensor1
    s2 = DistanceSensor(echo=23, trigger=22, max_distance=4.0)  # Sensor2
    s3 = DistanceSensor(echo=25, trigger=24, max_distance=4.0)  # Sensor3（正面）
    sensors = [s1, s2, s3]
 
    print(f"Teensy に接続中... ({SERIAL_PORT})")
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(1.5)
    ser.reset_input_buffer()
    print("接続完了！Sensor3正面・交替性転向反応を開始します。")
 
    state = "FORWARD"
    next_turn_dir = -1   # 最初は右(-1) → 次は左(+1) → 交互
    turn_start_t = 0.0
    cooldown_until = 0.0
 
    try:
        while True:
            now = time.monotonic()
            d1, d2, d3 = read_hcsr04_sequential(sensors, wait_s=0.04)
 
            if state == "FORWARD":
                if now >= cooldown_until and 0.02 < d3 <= THRESH_M:
                    direction = "右(-45°)" if next_turn_dir == -1 else "左(+45°)"
                    print(f"[検知] S3={d3*100:.1f}cm → 一旦停止して {direction} 旋回")
                    send_pwm(ser, 0, 0, 0)
                    time.sleep(0.15)
                    state = "TURNING"
                    turn_start_t = time.monotonic()
                else:
                    p1, p2, p3 = FORWARD_PWM_VEC
                    send_pwm(ser, p1, p2, p3)
                    print(
                        f"S1:{d1*100:5.1f}cm S2:{d2*100:5.1f}cm S3:{d3*100:5.1f}cm | "
                        f"FORWARD | PWM=({p1},{p2},{p3})"
                    )
 
            elif state == "TURNING":
                if now - turn_start_t >= TURN_45_SEC:
                    send_pwm(ser, 0, 0, 0)
                    time.sleep(0.15)
                    next_turn_dir *= -1
                    state = "FORWARD"
                    cooldown_until = time.monotonic() + COOLDOWN_SEC
                    print("[完了] 直進に復帰")
                else:
                    p1, p2, p3 = make_turn_pwm(next_turn_dir, TURN_BASE_PWM)
                    send_pwm(ser, p1, p2, p3)
                    print(f"S3:{d3*100:5.1f}cm | TURNING | PWM=({p1},{p2},{p3})")
 
    except KeyboardInterrupt:
        print("\n停止します。")
    finally:
        send_pwm(ser, 0, 0, 0)
        ser.close()
 
 
if __name__ == "__main__":
    main()