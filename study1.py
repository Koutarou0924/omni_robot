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
SCALE_PWM = 255.0
CPR = 631

KP = 1.0

KEY_TO_COMMANDS = {
    "w": (1.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0),
    "d": (0.0, -1.0, 0.0),
    "z": (0.0, 0.0, 1.0),
    "c": (0.0, 0.0, -1.0),
    "x": (0.0, 0.0, 0.0)
}

ser = None

pose = [0.0, 0.0, 0.0]
encoders = None

def build_inverse_kinematics_matrix(wheel_angles, robot_radius):
    inverse_kinematics_matrix = np.array(
        [[math.cos(a), math.sin(a), robot_radius] for a in wheel_angles]
    )
    return inverse_kinematics_matrix

j = build_inverse_kinematics_matrix(WHEEL_ANGLES, ROBOT_RADIUS)

def main():
    serial_connect()
    display_menu()
    update_encoders()

    try:
        while True:
            commands = input("command> ")
            if not handle_command(commands):
                break
    except KeyboardInterrupt:
        print("quitting...")
    finally:
        v_robot = [0.0, 0.0, 0.0]
        send_v_robot(v_robot)
        serial_close()
        print("bye!")

def serial_connect():
    global ser
    try:
        ser = serial.Serial(port = SERIAL_PORT, baudrate = BAUD_RATE, timeout = SERIAL_TIMEOUT)
        time.sleep(2)
        print(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud.")
    except Exception as e:
        print(f"Failed to connect to {SERIAL_PORT}: {e}")
        ser = None

def display_menu():
    print("test menu")

def handle_command(commands):
    if not commands:
        return True

    if commands == "q":
        return False

    if commands == "m":
        display_menu()
        return True

    if commands == "e":
        encoders = get_encoders()
        print(f"Encoders: {encoders}")
        return True

    if commands == "r":
        set_pose(0.0, 0.0, 0.0)
        print("Pose reset to (0.0, 0.0, 0.0)")
        return True

    if commands == "p":
        print(f"Pose: {pose}")
        return True

    if commands in KEY_TO_COMMANDS:
        v_robot = KEY_TO_COMMANDS[commands]
        send_v_robot(v_robot)
        return True
    
    parts = commands.split(",")

    if parts[0] == "r" and len(parts) == 4:
        try:
            distances = [float(p) for p in parts[1:]]
            move_relative(distances)
            return True
        except ValueError:
            print("Invalid distance value.")
            return True

    if parts[0] == "a" and len(parts) == 4:
        try:
            destinations = [float(p) for p in parts[1:]]
            move_absolute(destinations)
            return True
        except ValueError:
            print("Invalid destination value.")
            return True

    if len(parts) == 3:
        try:
            v_robot = [float(p) for p in parts]
            send_v_robot(v_robot)
            return True
        except ValueError:
            print("Invalid motion command.")
            return True

    print(f"Unknown command: {commands}")
    return True

def get_encoders():
    payload = "ENC\n"
    serial_write(payload)
    time.sleep(0.2)
    response = serial_read()
    if response.startswith("ENC_DATA:"):
        encoder_values_str = response.removeprefix("ENC_DATA:").strip().split(",")
        encoder_values = [int(val) for val in encoder_values_str]
        return encoder_values

def set_pose(x, y, theta):
    global pose
    pose = [x, y, theta]

def send_v_robot(v_robot):
    update_pose()
    update_encoders()
    v_wheel = inverse_kinematics(v_robot)
    pwm = v_to_pwm(v_wheel)
    send_pwm(pwm)

def move_relative(distances):
    destinations = [
        pose[0] + distances[0],
        pose[1] + distances[1],
        pose[2] + distances[2]
    ]
    move_absolute(destinations)

def inverse_kinematics(v_robot):
    v_robot_matrix = np.array(v_robot)
    v_wheel_matrix = j @ v_robot_matrix
    v_wheel = v_wheel_matrix.tolist()
    return v_wheel

def v_to_pwm(v_wheel):
    v_max = max(max(abs(v_wheel)), 1.0)
    pwm = v_wheel / v_max * SCALE_PWM
    return pwm

def send_pwm(pwm):
    p1, p2, p3 = pwm
    payload = f"{p1},{p2},{p3}\n"
    serial_write(payload)

def serial_write(payload):
    global ser
    try:
        ser.write(payload.encode())
    except Exception as e:
        print(f"Sending error: {e}")

def move_absolute(destinations):
    update_pose()
    while True:
        update_encoders()
        error_matrix = np.array(destinations) - np.array(pose)
        if np.linalg.norm(error_matrix) < 0.01:
            break
        error = error_matrix.tolist()
        v_robot = p_control(error)
        send_v_robot(v_robot)
        time.sleep(0.1)
        update_pose()

def serial_read():
    response = ser.readline().decode().strip()
    return response

def serial_close():
    global ser
    ser.close()

def p_control(error):
    v_robot = KP * error
    return v_robot

def update_pose():
    global pose
    d_count = calculate_d_count()
    d_wheel = d_count_to_d_wheel(d_count)
    d_robot = forward_kinematics(d_wheel)
    pose += d_robot

def update_encoders():
    global encoders
    encoders = get_encoders()

def forward_kinematics(d_wheel):
    d_wheel_matrix = np.array(d_wheel)
    j_inverse = np.linalg.inv(j)
    d_robot_matrix = j_inverse @ d_wheel_matrix
    d_robot = d_robot_matrix.tolist()
    return d_robot

def d_count_to_d_wheel(d_count):
    d_wheel = d_count / CPR * 2 * math.pi * WHEEL_RADIUS
    return d_wheel

def calculate_d_count():
    current_encoders = get_encoders()
    d_count = current_encoders - encoders
    return d_count

if __name__ == "__main__":
    main()