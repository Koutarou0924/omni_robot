import drive

(vx, vy, omega) = (float(x) for x in input("vx, vy, omega:").split(","))
p1, p2, p3 = drive.omni_inverse_kinematics(vx,vy,omega)
print("pwm1: {}, pwm2: {}, pwm3: {}".format(p1, p2, p3))