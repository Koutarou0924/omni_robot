import serial
import time
import math
import numpy as np

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
SERIAL_TIMEOUT = 0.1

WHEEL_ANGLES = [math.radians(90), math.radians(330), math.radians(210)]
WHEEL_RADIUS = 0.05
ROBOT_RADIUS = 0.3
SCALE_PWM = 120.0
CPR = 631
ENCODER_INDICES = [0, 1, 2]
MOVE_TIMEOUT = 10.0

KP = 1.0

KEY_TO_COMMANDS = {
    "w": [1.0, 0.0, 0.0],
    "s": [-1.0, 0.0, 0.0],
    "a": [0.0, 1.0, 0.0],
    "d": [0.0, -1.0, 0.0],
    "z": [0.0, 0.0, 45.0],
    "c": [0.0, 0.0, -45.0],
    "x": [0.0, 0.0, 0.0]
}

ser = None

pose = [0.0, 0.0, 0.0]
encoders = None

j = np.array(
        [[math.cos(a), math.sin(a), ROBOT_RADIUS] for a in WHEEL_ANGLES]
    )

def main():
    serial_connect()
    display_menu()
    update_encoders()

    try:
        while True:
            commands = input("\ncommand> ")

            if not handle_command(commands):
                break

    except KeyboardInterrupt:
        print("Interrupted.")

    finally:
        v_robot = [0.0, 0.0, 0.0]
        send_v_robot(v_robot)
        serial_close()
        print("bye!\n")

def serial_connect():
    global ser
    try:
        ser = serial.Serial(port = SERIAL_PORT, baudrate = BAUD_RATE, timeout = SERIAL_TIMEOUT)
        time.sleep(2)
        print(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud.")
    except Exception as e:
        print(f"Failed to connect to {SERIAL_PORT}: {e}")
        ser = None

def serial_write(payload: str):
    global ser
    try:
        ser.write(payload.encode())
    except Exception as e:
        print(f"Serial writing error: {e}")

def serial_read():
    try:
        response = ser.readline().decode().strip()
        return response
    except Exception as e:
        print(f"Serial reading error: {e}")
        return None

def serial_close():
    global ser

    try:
        ser.close()
        print("Serial closed.")

    except Exception as e:
        print(f"Serial closing error: {e}")

def display_menu():
    print("\n=== 3輪オムニ制御メニュー ===")
    print("  w/s/a/d         : 前後・左右平行移動")
    print("  z/c             : 左/右旋回")
    print("  x               : 停止")
    print("  r,<x>,<y>,<deg> : 相対位置制御（例: r,1.0,0.9,90）")
    print("  a,<x>,<y>,<deg> : 絶対位置制御（例: a,1.0,0.5,0）")
    print("  vx,vy,w         : 速度直接指定（例: 0.3,0,0）")
    print("  e               : 6エンコーダ値表示")
    print("  p               : 現在の推定姿勢 (X, Y, theta) 表示")
    print("  r               : 推定姿勢を (0, 0, 0) にリセット")
    print("  m               : このメニューを再表示")
    print("  q               : 終了")

def handle_command(commands: str):
    if not commands:
        return True

    if commands == "q":
        return False

    if commands == "m":
        display_menu()
        return True

    if commands == "e":
        encoder_values = get_encoder_values()
        print(f"Encoders: {encoder_values}")
        return True

    if commands == "r":
        set_pose(0.0, 0.0, 0.0)
        print("Pose reset to (0.0, 0.0, 0.0)")
        return True

    if commands == "p":
        update_pose()
        pose_display = robot_to_operate(pose)
        print(f"Pose: {pose_display}")
        return True

    if commands in KEY_TO_COMMANDS:
        v_operate = KEY_TO_COMMANDS[commands]
        v_robot = operate_to_robot(v_operate)
        send_v_robot(v_robot)
        return True
    
    parts = commands.split(",")

    if parts[0] == "r" and len(parts) == 4:
        try:
            distances_operate = [float(p) for p in parts[1:]]
            distances = operate_to_robot(distances_operate)
            move_relative(distances)
            return True
        
        except Exception as e:
            print(f"Invalid distance value: {e}")
            return True

    if parts[0] == "a" and len(parts) == 4:
        try:
            destinations_operate = [float(p) for p in parts[1:]]
            destinations = operate_to_robot(destinations_operate)
            move_absolute(destinations)
            return True
        
        except Exception as e:
            print(f"Invalid destination value: {e}")
            return True

    if len(parts) == 3:
        try:
            v_operate = [float(p) for p in parts]
            v_robot = operate_to_robot(v_operate)
            send_v_robot(v_robot)
            return True
        
        except Exception as e:
            print(f"Invalid motion command: {e}")
            return True

    print(f"Unknown command: {commands}")
    return True

def get_encoder_values():
    payload = "ENC\n"
    serial_write(payload)
    time.sleep(0.02)
    start_time = time.monotonic()

    try:
        while time.monotonic() - start_time < 0.2:
            if ser.in_waiting > 0:
                response = serial_read()
                
                if response.startswith("ENC_DATA:"):
                    encoder_values_str = response.removeprefix("ENC_DATA:").strip().split(",")
                    encoder_values = [int(val) for val in encoder_values_str]
                    return encoder_values
            
            time.sleep(0.01)

        print("Timed out while reading encoder values.")
        encoder_values = None
        return encoder_values
    
    except Exception as e:
        print(f"Error reading encoder values: {e}")
        encoder_values = None
        return encoder_values

def get_encoders():
    try:
        encoder_values = get_encoder_values()
        encoders = [encoder_values[i] for i in ENCODER_INDICES]
        return encoders

    except Exception as e:
        print(f"Error getting encoders: {e}")
        encoders = None
        return encoders

def set_pose(x: float, y: float, theta: float):
    global pose
    pose = [x, y, theta]

def send_v_robot(v_robot: list[float]):
    v_wheel = inverse_kinematics(v_robot)
    pwm = v_to_pwm(v_wheel)
    send_pwm(pwm)

def move_relative(distances: list[float]):
    update_pose()
    destinations = [pose[i] + distances[i] for i in range(3)]
    move_absolute(destinations)

def move_absolute(destinations: list[float]):
    start_time = time.monotonic()

    try:
        while True:
            if time.monotonic() - start_time > MOVE_TIMEOUT:
                print("Movement timeout.")
                break

            update_pose()
            error = [destinations[i] - pose[i] for i in range(3)]
            e1, e2, e3 = error

            if all(abs(e) < 0.01 for e in [e1, e2]) and abs(e3) < 0.1:
                print("Arrived at the destinations.")
                break

            v_robot = p_control(error)
            send_v_robot(v_robot)
            p1, p2, p3 = robot_to_operate(pose)
            e1, e2, e3 = robot_to_operate(error)
            print(f"Current Pose: {p1:.3f}, {p2:.3f}, {p3:.3f}")
            print(f"Error: {e1:.3f}, {e2:.3f}, {e3:.3f}")
            time.sleep(0.03)

    except KeyboardInterrupt:
        print("Interrupted.")
    
    finally:
        v_robot = [0.0, 0.0, 0.0]
        send_v_robot(v_robot)

def inverse_kinematics(v_robot: list[float]) -> list[float]:
    v_robot_matrix = np.array(v_robot)
    v_wheel_matrix = j @ v_robot_matrix
    v_wheel = v_wheel_matrix.tolist()
    return v_wheel

def forward_kinematics(d_wheel: list[float]) -> list[float]:
    d_wheel_matrix = np.array(d_wheel)
    j_inverse = np.linalg.inv(j)
    d_robot_matrix = j_inverse @ d_wheel_matrix
    d_robot = d_robot_matrix.tolist()
    return d_robot

def v_to_pwm(v_wheel: list[float]):
    v_max = max(max(abs(v) for v in v_wheel), 1.0)
    pwm = [v / v_max * SCALE_PWM for v in v_wheel]
    return pwm

def send_pwm(pwm: list[float]):
    p1, p2, p3 = pwm
    payload = f"{p1},{p2},{p3}\n"
    serial_write(payload)

def p_control(error: list[float]):
    v_robot = [KP * e for e in error]
    return v_robot

def update_pose():
    global pose
    d_robot = calculate_d_robot()
    pose = [pose[i] + d_robot[i] for i in range(3)]

def update_encoders():
    global encoders
    encoders = get_encoders()

def d_count_to_d_wheel(d_count: list[int]):
    d_wheel = [dc / CPR * 2 * math.pi * WHEEL_RADIUS for dc in d_count]
    return d_wheel

def calculate_d_count():
    global encoders
    current_encoders = get_encoders()

    try:
        d_count = [current_encoders[i] - encoders[i] for i in range(3)]
        encoders = current_encoders
        return d_count

    except Exception as e:
        print(f"Error calculating d_count: {e}")
        d_count = [0, 0, 0]
        return d_count

def calculate_d_robot():
    d_count = calculate_d_count()
    d_wheel = d_count_to_d_wheel(d_count)
    d_robot = forward_kinematics(d_wheel)
    return d_robot

def degrees_to_radians(degrees):
    radians = degrees * math.pi / 180.0
    return radians

def radians_to_degrees(radians):
    degrees = radians * 180.0 / math.pi
    return degrees

def operate_to_robot(_operate: list):
    x, y, theta = _operate
    x *= -1
    y *= -1
    theta = degrees_to_radians(theta)
    _robot = [x, y, theta]
    return _robot

def robot_to_operate(_robot: list):
    x, y, theta = _robot
    x *= -1
    y *= -1
    theta = radians_to_degrees(theta)
    _operate = [x, y, theta]
    return _operate

if __name__ == "__main__":
    main()