import socket
import time

# 创建UDP客户端
udp_client_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
# userMsg = {"joint1":0.305,"joint2":-0.0745,"joint3":-1.88,"joint4":-1.51,"joint5":0.244,"joint6":-2.84}
# userMsg = {"joint1":0.427,"joint2":-0.0135,"joint3":-2.35,"joint4":-4.62,"joint5":-0.46,"joint6":0.61,"act_r_f_joint1_1":1.46}
# userMsg = {"joint1":0.734,"joint2":0.322,"joint3":1.6,"joint4":-2.24,"joint5":-0.702,"joint6":0}
zero_pos = {
    "joint1": 0,
    "joint2": 0,
    "joint3": 0,
    "joint4": 0,
    "joint5": 0,
    "joint6": 0,
}

initial_joint_values = {
    "joint1": -1.77,
    "joint2": 0,
    "joint3": 2.12,
    "joint4": -1.68,
    "joint5": 1.76,
    "joint6": 0,
}
num_steps = 1000
step_sizes = {
    key: (initial_joint_values[key] - zero_pos[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = zero_pos.copy()
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.5)

time.sleep(1)
target_joint_values = {
    "joint1": -1.77,
    "joint2": 0.109,
    "joint3": 2.09,
    "joint4": -1.63,
    "joint5": 1.76,
    "joint6": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0,
    "act_r_f_joint1_4": 0,
    "act_r_f_joint1_1": 1.56,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 0,
    "act_r_f_joint3_3": 0,
    "act_r_f_joint3_4": 0,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0,
    "act_r_f_joint4_3": 0,
    "act_r_f_joint4_4": 0,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 0,
    "act_r_f_joint5_3": 0,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.793,
    "act_r_f_joint1_4": 1.16,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 1.3,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0.6,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "joint1": -1.77,
    "joint2": 0.109,
    "joint3": 2.09,
    "joint4": -1.63,
    "joint5": 1.76,
    "joint6": 0,
}
target_joint_values = {
    "joint1": -1.77,
    "joint2": -0.09,
    "joint3": 2.17,
    "joint4": -1.72,
    "joint5": 1.76,
    "joint6": 0,
}
num_steps = 150
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


initial_joint_values = {
    "joint1": -1.77,
    "joint2": -0.09,
    "joint3": 2.17,
    "joint4": -1.72,
    "joint5": 1.76,
    "joint6": 0,
}
target_joint_values = {
    "joint1": 0.519,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.15,
    "joint5": -0.6,
    "joint6": 0.214,
}
num_steps = 400
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)

time.sleep(1)
initial_joint_values = {
    "joint1": 0.519,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.15,
    "joint5": -0.6,
    "joint6": 0.214,
}
target_joint_values = {
    "joint1": 0.52,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.39,
    "joint5": -0.6,
    "joint6": 0.427,
}
num_steps = 200
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.793,
    "act_r_f_joint1_4": 1.16,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 1.3,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0.6,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.2,
    "act_r_f_joint1_4": 0.8,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 1.3,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0.6,
}
num_steps = 300
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "joint1": 0.52,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.39,
    "joint5": -0.6,
    "joint6": 0.427,
}
target_joint_values = {
    "joint1": 0.52,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.5,
    "joint5": -0.6,
    "joint6": 0.55,
}
num_steps = 300
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.2,
    "act_r_f_joint1_4": 0.8,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 1.3,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0.6,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.2,
    "act_r_f_joint1_4": 0.8,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 0.8,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 0.8,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0.6,
}
num_steps = 300
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0.2,
    "act_r_f_joint1_4": 0.8,
    "act_r_f_joint1_1": 1.57,
    "act_r_f_joint2_2": 0.533,
    "act_r_f_joint2_3": 0.799,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0.3,
    "act_r_f_joint3_2": 0.507,
    "act_r_f_joint3_3": 1.07,
    "act_r_f_joint3_4": 0.8,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0.39,
    "act_r_f_joint4_3": 1.07,
    "act_r_f_joint4_4": 0.8,
    "act_r_f_joint4_1": 0.222,
    "act_r_f_joint5_2": 0.305,
    "act_r_f_joint5_3": 0.916,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0.6,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0,
    "act_r_f_joint1_4": 0,
    "act_r_f_joint1_1": 1.56,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 0,
    "act_r_f_joint3_3": 0,
    "act_r_f_joint3_4": 0,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0,
    "act_r_f_joint4_3": 0,
    "act_r_f_joint4_4": 0,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 0,
    "act_r_f_joint5_3": 0,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)

time.sleep(1)
initial_joint_values = {
    "joint1": 0.52,
    "joint2": 0.322,
    "joint3": 1.41,
    "joint4": -2.5,
    "joint5": -0.6,
    "joint6": 0.55,
}
target_joint_values = {
    "joint1": 0,
    "joint2": 0,
    "joint3": 0,
    "joint4": 0,
    "joint5": 0,
    "joint6": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "drone_r_jaw": 0,
    "drone_l_jaw": 0,
    "slideblock": 0,
    "batt_u_jaw": 0,
    "batt_l_jaw": 0,
}
target_joint_values = {
    "drone_r_jaw": -0.02,
    "drone_l_jaw": 0.02,
    "slideblock": 0.12,
    "batt_u_jaw": 0.015,
    "batt_l_jaw": -0.0154,
}
num_steps = 50
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {"sliderod": 0}
target_joint_values = {"sliderod": 0.1}
num_steps = 50
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {"sliderod": 0.1}
target_joint_values = {"sliderod": 0}
num_steps = 50
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {"slideblock": 0.12, "batt_u_jaw": 0.015, "batt_l_jaw": -0.0154}
target_joint_values = {"slideblock": 0, "batt_u_jaw": 0, "batt_l_jaw": 0}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0,
    "act_r_f_joint1_4": 0,
    "act_r_f_joint1_1": 1.56,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 0,
    "act_r_f_joint3_3": 0,
    "act_r_f_joint3_4": 0,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0,
    "act_r_f_joint4_3": 0,
    "act_r_f_joint4_4": 0,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 0,
    "act_r_f_joint5_3": 0,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 1.3,
    "act_r_f_joint1_4": 1.3,
    "act_r_f_joint1_1": 0,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 1.3,
    "act_r_f_joint3_3": 1.3,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 1.3,
    "act_r_f_joint4_3": 1.3,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 1.3,
    "act_r_f_joint5_3": 1.3,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


initial_joint_values = {
    "joint1": 0,
    "joint2": 0,
    "joint3": 0,
    "joint4": 0,
    "joint5": 0,
    "joint6": 0,
}
target_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.811,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


initial_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.811,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
target_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.825,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


initial_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.825,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
target_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.811,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


initial_joint_values = {
    "joint1": -0.732,
    "joint2": -0.105,
    "joint3": 0.811,
    "joint4": 0.475,
    "joint5": 1.83,
    "joint6": 0.0305,
}
target_joint_values = {
    "joint1": 0,
    "joint2": 0,
    "joint3": 0,
    "joint4": 0,
    "joint5": 0,
    "joint6": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 1.3,
    "act_r_f_joint1_4": 1.3,
    "act_r_f_joint1_1": 0,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 1.3,
    "act_r_f_joint3_3": 1.3,
    "act_r_f_joint3_4": 1.3,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 1.3,
    "act_r_f_joint4_3": 1.3,
    "act_r_f_joint4_4": 1.3,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 1.3,
    "act_r_f_joint5_3": 1.3,
    "act_r_f_joint5_4": 1.3,
    "act_r_f_joint5_1": 0,
}
target_joint_values = {
    "act_r_f_joint1_2": 0,
    "act_r_f_joint1_3": 0,
    "act_r_f_joint1_4": 0,
    "act_r_f_joint1_1": 0,
    "act_r_f_joint2_2": 0,
    "act_r_f_joint2_3": 0,
    "act_r_f_joint2_4": 0,
    "act_r_f_joint2_1": 0,
    "act_r_f_joint3_2": 0,
    "act_r_f_joint3_3": 0,
    "act_r_f_joint3_4": 0,
    "act_r_f_joint3_1": 0,
    "act_r_f_joint4_2": 0,
    "act_r_f_joint4_3": 0,
    "act_r_f_joint4_4": 0,
    "act_r_f_joint4_1": 0,
    "act_r_f_joint5_2": 0,
    "act_r_f_joint5_3": 0,
    "act_r_f_joint5_4": 0,
    "act_r_f_joint5_1": 0,
}
num_steps = 20
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)


time.sleep(1)
initial_joint_values = {"drone_r_jaw": -0.02, "drone_l_jaw": 0.02}
target_joint_values = {"drone_r_jaw": 0, "drone_l_jaw": 0}
num_steps = 50
step_sizes = {
    key: (target_joint_values[key] - initial_joint_values[key]) / num_steps
    for key in initial_joint_values
}
current_joint_values = initial_joint_values.copy()
udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
time.sleep(1)
for _ in range(num_steps):
    for key in current_joint_values:
        current_joint_values[key] += step_sizes[key]
    udp_client_socket.sendto(str(current_joint_values).encode(), ("127.0.0.1", 12345))
    time.sleep(0.1)
