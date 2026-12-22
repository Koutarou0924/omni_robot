import time
import serial
from gpiozero import DistanceSensor

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
EMERGENCY_STOP_M = 0.15   # S1 または S2 が 15cm 以下で強制終了
THRESH_M = 0.30           # S3 反応距離 (30cm)
PWM_STOP = (0, 0, 0)
PWM_FWD = (0, -100, 100)
PWM_REV = (0, 100, -100)
PWM_TURN_A = (-100, -100, -100)  # 45度旋回A[span_6](start_span)[span_6](end_span)
PWM_TURN_B = (100, 100, 100)     # 45度旋回B[span_7](start_span)[span_7](end_span)
TURN_45_SEC = 0.60        # 45度旋回時間（実機で要調整）
REV_SEC = 1.00            # 後退時間（メモの「1秒」相当）[span_8](start_span)[span_8](end_span)
STOP_SEC = 0.20           # 一時停止時間

class EmergencyStopError(Exception):
   """S1 または S2 が 15cm 以下になったときの強制終了"""

def send_pwm(ser: serial.Serial, pwm: tuple[int, int, int]):
   p1, p2, p3 = pwm
   ser.write(f"{p1},{p2},{p3}\n".encode("ascii"))

def read_sensors(sensors, wait_s: float = 0.04):
   dists = []
   for s in sensors:
       dists.append(s.distance)
       time.sleep(wait_s)
   d1, d2, d3 = dists
   if (0.0 < d1 <= EMERGENCY_STOP_M) or (0.0 < d2 <= EMERGENCY_STOP_M):
       raise EmergencyStopError(
           f"S1={d1*100:.1f}cm, S2={d2*100:.1f}cm (<= {EMERGENCY_STOP_M*100:.0f}cm)"
       )
   return d1, d2, d3

def run_for(ser, sensors, pwm, duration_s: float, label: str):
   end_t = time.monotonic() + duration_s
   while time.monotonic() < end_t:
       d1, d2, d3 = read_sensors(sensors)
       send_pwm(ser, pwm)
       print(f"[{label}] S1:{d1*100:5.1f} S2:{d2*100:5.1f} S3:{d3*100:5.1f} PWM={pwm}")

def is_near_30cm(d3: float) -> bool:
   return 0.02 < d3 <= THRESH_M

def run_turn_branch(ser, sensors, turn_pwm, branch_name: str):
   """旋回 → S3<=30cmなら後退して再旋回、>30cmなら抜ける""[span_9](start_span)"[span_9](end_span)"""
   while True:
       run_for(ser, sensors, PWM_STOP, STOP_SEC, f"{branch_name}:STOP")
       run_for(ser, sensors, turn_pwm, TURN_45_SEC, f"{branch_name}:TURN")
       _, _, d3 = read_sensors(sensors)
       if is_near_30cm(d3):
           run_for(ser, sensors, PWM_REV, REV_SEC, f"{branch_name}:REV<=30cm")
       else:
           break

def main():
   s1 = DistanceSensor(echo=27, trigger=17, max_distance=4.0)
   s2 = DistanceSensor(echo=23, trigger=22, max_distance=4.0)
   s3 = DistanceSensor(echo=25, trigger=24, max_distance=4.0)
   sensors = [s1, s2, s3]
   ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
   time.sleep(1.5)
   ser.reset_input_buffer()
   turn_sequence = [
       ("A", PWM_TURN_A),
       ("B", PWM_TURN_B),
   ]
   step_idx = 0
   try:
       while True:
           # 1. S3が30cmを超えるまで直進
           while True:
               d1, d2, d3 = read_sensors(sensors)
               if is_near_30cm(d3):
                   break
               send_pwm(ser, PWM_FWD)
               print(f"[FWD] S1:{d1*100:5.1f} S2:{d2*100:5.1f} S3:{d3*100:5.1f}")
           # 2. A → B → A → B の順で旋回＆後退分岐を実行[span_10](start_span)[span_10](end_span)
           branch_name, turn_pwm = turn_sequence[step_idx % 2]
           run_turn_branch(ser, sensors, turn_pwm, branch_name)
           step_idx += 1
   except EmergencyStopError as e:
       print(f"\n[強制終了] {e}")
   except KeyboardInterrupt:
       print("\n[中断] Ctrl+C")
   finally:
       send_pwm(ser, PWM_STOP)
       time.sleep(0.05)
       send_pwm(ser, PWM_STOP)
       ser.close()

if __name__ == "__main__":
   main()