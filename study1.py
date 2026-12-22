import serial
import time
import math
import numpy as np

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
SERIAL_TIMEOUT = 0.1

WHEEL_ANGLES = [math.radians(90), math.radians(330), math.radians(210)]
WHEEL_RADIUS = 0.05
SCALE_PWM = 255.0

KEY_TO_CMD = {
    "w": (1, 0, 0)
}

ser = None

def build_inv_kinematics_matrix(wheel_angles, wheel_radius):
    return np.array(
        [[math.cos(a), math.sin(a), wheel_radius] for a in wheel_angles]
    )

inv_kinematics_matrix = build_inv_kinematics_matrix(WHEEL_ANGLES, WHEEL_RADIUS)

def main():
    serial_connect()
    display_menu()

    try:
        while True:
            cmd = input("command> ")
            if not handle_command(cmd):
                break
    except KeyboardInterrupt:
        print("exiting...")
    finally:
        handle_command("exit")
        print("bye!")

def serial_connect():
    try:
        global ser
        ser = serial.Serial(port=SERIAL_PORT, baudrate=BAUD_RATE, timeout=SERIAL_TIMEOUT)
        time.sleep(2)
        print(f"Connected to {SERIAL_PORT} at {BAUD_RATE} baud.")
    except Exception as e:
        print(f"Failed to connect to {SERIAL_PORT}: {e}")
        ser = None

def display_menu():
    print("test menu")

def handle_command(cmd):
    if not cmd:
        return True

    if cmd == "exit":
        return False

    if cmd == "help":
        display_menu()
        return True

    if cmd == "enc":
        enc = get_encoders()
        print(f"Encoders: {enc}")
        return True

    if cmd == "reset":
        set_pose(0, 0, 0)
        print("Pose reset to (0, 0, 0)")
        return True

    if cmd == "pose":
        pose = get_pose()
        print(f"Pose: {pose}")
        return True

    if cmd in KEY_TO_CMD:
        vx, vy, omega = KEY_TO_CMD[cmd]
        send_motion(vx, vy, omega)
        return True
    
    parts = cmd.split(",")

    if parts[0] == "r" and len(parts) == 4:
        try:
            dist = float(parts[1:])
            move_relative(dist)
            return True
        except ValueError:
            print("Invalid distance value.")
            return True

    if parts[0] == "a" and len(parts) == 4:
        try:
            dest = float(parts[1:])
            move_absolute(dest)
            return True
        except ValueError:
            print("Invalid destination value.")
            return True

    if len(parts) == 3:
        try:
            send_motion(float(parts))
            return True
        except ValueError:
            print("Invalid motion command.")
            return True

    print(f"Unknown command: {cmd}")
    return True

def get_encoders():
    global ser
    if ser is None:
        print("Serial connection not established.")
        return None
    
    try:
        ser.write(b"ENC\n")
        time.sleep(0.02)
        response = ser.readline().decode().strip()
        if response.startswith("ENC_DATA:"):
            enc_values = response.removeprefix("ENC_DATA:").strip().split(",")
            return [int(val) for val in enc_values]
    except Exception as e:
        print(f"Error reading encoders: {e}")
        return None

def set_pose(x, y, theta):
    global pose
    pose = (x, y, theta)

def get_pose():
    global pose
    return pose

def send_motion(vx, vy, omega):
    p1, p2, p3 = inv_kinematics(vx, vy, omega)
    send_commands(p1, p2, p3)

def move_relative(distances):
    global pose
    target_pose = (
        pose[0] + distances[0],
        pose[1] + distances[1],
        pose[2] + distances[2]
    )
    move_to_pose(target_pose)

def move_absolute(destinations):
    move_to_pose(tuple(destinations))

def inv_kinematics(vx, vy, omega):
    twist = np.array([vx, vy, omega])
    wheel_velocities = np.dot(inv_kinematics_matrix, twist)
    max_vel = max(np.max(np.abs(wheel_velocities)), 1)
    return wheel_velocities / max_vel * SCALE_PWM

def send_commands(command):
    payload = command if command.endswith("\n") else command + "\n"
    global ser
    if ser is None:
        print("Serial connection not established.")
        return
    
    try:
        ser.write(payload.encode())
        time.sleep(0.02)
        read_response()
    except Exception as e:
        print(f"Error sending command: {e}")
        reconnect_serial()

def move_to_pose(target_pose):
    global pose
    while True:
        current_pose = get_pose()
        error = np.array(target_pose) - np.array(current_pose)
        if np.linalg.norm(error) < 0.01:
            break
        vx, vy, omega = compute_control_command(error)
        send_motion(vx, vy, omega)
        time.sleep(0.1)

def read_response():
    global ser
    if ser is None:
        return
    response = ser.readline().decode().strip()
    if response:
        print(f"Response: {response}")

def reconnect_serial():
    global ser
    if ser is not None:
        ser.close()
    serial_connect()

def compute_control_command(error):
    Kp = 1.0
    return Kp * error

if __name__ == "__main__":
    main()