import math

# --- Teensyとのシリアル通信設定 ---
PORT = "/dev/ttyACM0"  # Teensyの接続ポート
BAUD_RATE = 115200
SERIAL_TIMEOUT = 0.1

# --- 制御用のパラメータ（実機に合わせて調整） ---
WHEEL_RADIUS = 0.05  # タイヤ半径 [m]
PPR = 1200  # 1回転あたりのエンコーダパルス数
DIST_PER_PULSE = (
    2.0 * math.pi * WHEEL_RADIUS
) / PPR  # 1パルスあたりの移動距離 [m]
WHEEL_ANGLES = [math.radians(90), math.radians(330), math.radians(210)]
ROBOT_RADIUS = 0.3  # 機体サイズの係数(ロボット半径を参考に調整)
SCALE = 255.0  # PWMスケール（床の状況に合わせて調整）

# 正面方向のオフセット [deg]
# 例: 物理的な +X 軸から反時計回りに 90° 方向を「正面」にしたいなら 90.0
FRONT_OFFSET_DEG = 180

# --- 6エンコーダ / オドメトリ（受動輪）用設定 ---
NUM_ENCODERS = 6
ODOM_ENC_INDICES = (0, 1, 2)  # まずは駆動輪なら (0, 1, 2) に変更してOK
ODOM_ENC_SIGNS = (1, 1, 1)

# 受動輪の仕様が確定したらここを更新（未確定の間は駆動輪と合わせる）
ODOM_WHEEL_RADIUS = 0.05
ODOM_PPR = PPR
ODOM_GEAR_RATIO = 1.0
ODOM_WHEEL_ANGLES = WHEEL_ANGLES

# --- 動作モード ---
SIMULATION_MODE = False  # 実機が見つからない場合はTrueに設定
sim_encoders = [0, 0, 0, 0, 0, 0]  # シミュレーションモード用のエンコーダ値（6軸）

# --- 位置制御ゲイン・許容誤差（要調整） ---
CTRL_LOOP_DT = 0.03

MOVE_KP = 1.5
MOVE_MIN_SPEED = 0.15
MOVE_POS_TOL = 0.03

ROT_KP = 1.8
ROT_MIN_OMEGA = 0.20
ROT_ANG_TOL_RAD = math.radians(2.0)

POSE_KP_XY = 1.2
POSE_KP_THETA = 1.8
POSE_MAX_V = 0.6
POSE_MAX_W = 0.8
POSE_POS_TOL = 0.02
POSE_ANG_TOL_RAD = math.radians(3.0)

MOVE_TIMEOUT_S = 10.0
ROTATE_TIMEOUT_S = 15.0
POSE_TIMEOUT_S = 15.0
