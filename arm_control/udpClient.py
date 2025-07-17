import socket
import time

# 创建UDP客户端
udp_client_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

initial_joint_values = {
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
