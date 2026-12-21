import math
import time
from gpiozero import DistanceSensor
 
 
def normalize_angle(rad: float) -> float:
    """角度を -pi 〜 +pi に正規化する"""
    return math.atan2(math.sin(rad), math.cos(rad))
 
 
class PillBugController:
    def __init__(self, thresh_m: float = 0.30, turn_deg: float = 45.0):
        self.thresh_m = thresh_m                  # 反応距離: 0.30 m (30 cm)
        self.turn_rad = math.radians(turn_deg)    # 旋回角度: 45 deg
 
        # 初回は右 (-1: 時計回り = CW) からスタート
        # 旋回完了のたびに +1 (左: CCW) ⇄ -1 (右: CW) に切り替わる
        self.next_turn_dir = -1
        self.state = "FORWARD"
        self.target_yaw = 0.0
 
        # 速度・ゲイン設定
        self.forward_speed = 0.25                 # 直進速度 [m/s]
        self.yaw_kp = 2.0                         # 旋回Pゲイン
        self.max_omega = 1.2                      # 最大角速度 [rad/s]
        self.yaw_tol = math.radians(2.0)          # 到達許容誤差 (2 deg)
 
        # 直進復帰直後の連続反応を防ぐクールダウン
        self.cooldown_sec = 0.35
        self.cooldown_timer = 0.0
 
    def update(self, front_dist_m: float, current_yaw_rad: float, dt: float):
        if self.cooldown_timer > 0.0:
            self.cooldown_timer = max(0.0, self.cooldown_timer - dt)
 
        # 異常値（2cm以下・4m以上）を除外
        valid = 0.02 < front_dist_m < 4.0
 
        if self.state == "FORWARD":
            if self.cooldown_timer <= 0.0 and valid and front_dist_m <= self.thresh_m:
                self.target_yaw = normalize_angle(
                    current_yaw_rad + self.next_turn_dir * self.turn_rad
                )
                self.state = "TURNING"
                direction = "右(-45°)" if self.next_turn_dir == -1 else "左(+45°)"
                print(f"[検知] {front_dist_m*100:.1f} cm → {direction} 旋回開始")
                return 0.0, 0.0, 0.0
 
            return self.forward_speed, 0.0, 0.0
 
        elif self.state == "TURNING":
            err = normalize_angle(self.target_yaw - current_yaw_rad)
            if abs(err) <= self.yaw_tol:
                self.next_turn_dir *= -1  # 次回の向きを反転
                self.state = "FORWARD"
                self.cooldown_timer = self.cooldown_sec
                print("[完了] 直進へ復帰")
                return 0.0, 0.0, 0.0
 
            omega = max(-self.max_omega, min(self.max_omega, self.yaw_kp * err))
            return 0.0, 0.0, omega
 
 
def read_hcsr04_sequential(sensors: list[DistanceSensor], wait_s: float = 0.04) -> list[float]:
    """クロストーク防止のため1個ずつ順番に計測して距離[m]リストを返す"""
    dists = []
    for s in sensors:
        dists.append(s.distance)
        time.sleep(wait_s)
    return dists
 
 
# --- 実機連携用フック（ここをBNO055 / Teensy / ROS 2に合わせて差し替え） ---
def get_current_yaw_rad() -> float:
    # 例: BNO055から取得したヨー角（反時計回り CCW が正）をラジアンで返す
    return 0.0
 
 
def send_cmd_vel(vx: float, vy: float, omega: float):
    # 例: ROS 2 の /cmd_vel publish や Teensy 4.1 へのシリアル送信
    pass
 
 
def main():
    # 指定配線に合わせた定義 (echo, trigger)
    s1 = DistanceSensor(echo=27, trigger=17, max_distance=4.0)  # Sensor1 (正面)
    s2 = DistanceSensor(echo=23, trigger=22, max_distance=4.0)  # Sensor2
    s3 = DistanceSensor(echo=25, trigger=24, max_distance=4.0)  # Sensor3
    sensors = [s1, s2, s3]
 
    controller = PillBugController(thresh_m=0.30, turn_deg=45.0)
    prev_time = time.monotonic()
 
    print("ダンゴムシ走行（交替性転向反応）を開始します。Ctrl+C で終了。")
    try:
        while True:
            now = time.monotonic()
            dt = max(now - prev_time, 1e-3)
            prev_time = now
 
            d1, d2, d3 = read_hcsr04_sequential(sensors, wait_s=0.04)
            yaw_rad = get_current_yaw_rad()
 
            # Sensor1（正面）で30cm判定を行う
            vx, vy, omega = controller.update(d1, yaw_rad, dt)
            send_cmd_vel(vx, vy, omega)
 
            print(
                f"S1:{d1*100:5.1f}cm S2:{d2*100:5.1f}cm S3:{d3*100:5.1f}cm | "
                f"State:{controller.state:7s} | cmd=({vx:.2f}, {vy:.2f}, {omega:.2f})"
            )
    except KeyboardInterrupt:
        send_cmd_vel(0.0, 0.0, 0.0)
        print("\n停止して終了しました。")
 
 
if __name__ == "__main__":
    main()