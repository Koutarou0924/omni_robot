import math

# --- Teensyとのシリアル通信設定 ---
PORT = "/dev/ttyACM0"  # Teensyの接続ポート
BAUD_RATE = 115200

# --- 制御用のパラメータ（実機に合わせて調整） ---
WHEEL_RADIUS = 0.05   # タイヤ半径 [m]
PPR = 1200            # 1回転あたりのエンコーダパルス数
DIST_PER_PULSE = (2.0 * math.pi * WHEEL_RADIUS) / PPR # 1パルスあたりの移動距離 [m]
WHEEL_ANGLES = [math.radians(90), math.radians(210), math.radians(330)]
ROBOT_RADIUS = 0.3  # 機体サイズの係数(ロボット半径を参考に調整)
SCALE = 100.0  # PWMスケール（床の状況に合わせて調整）

SIMULATION_MODE = False  # 実機が見つからない場合はTrueに設定
sim_encoders = [0, 0, 0]  # シミュレーションモード用のエンコーダ値