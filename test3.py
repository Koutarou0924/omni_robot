import study1

v_robot_tuple = (1, 1, 1)
v_robot_list = [1, 1, 1]

v_wheel_tuple = study1.inverse_kinematics(v_robot_tuple)
v_wheel_list = study1.inverse_kinematics(v_robot_list)

print(f"tuple: {v_wheel_tuple}")
print(f"list: {v_wheel_list}")

max = max(max([0, 0, 0]), 0)

print(f"max: {max}")