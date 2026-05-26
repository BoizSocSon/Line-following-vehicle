import os
import math
import numpy as np
import matplotlib.pyplot as plt
try:
    from scipy.optimize import least_squares
    from scipy.sparse import lil_matrix
except ImportError:
    print("Vui lòng cài đặt thư viện toán học scipy bằng lệnh: pip install scipy numpy matplotlib")
    exit(1)

DIST_CALIBRATION = 95.0 / 280.0
WHEEL_DIAMETER_CM = 6.5
ENCODER_HOLES = 20
CM_PER_TICK = ((math.pi * WHEEL_DIAMETER_CM) / ENCODER_HOLES) * DIST_CALIBRATION
YAW_CALIBRATION = 1.05

def wrap_angle(angle):
    """Giới hạn góc trong khoảng [-pi, pi]"""
    return (angle + np.pi) % (2 * np.pi) - np.pi

def load_and_estimate_odometry(filepath):
    """
    Đọc file CSV và tái tạo quỹ đạo (Odometry) thô 
    Kết hợp EKF/Odom đơn giản từ Encoder và Gyro
    """
    keyframes = []
    odom_edges = []

    if not os.path.exists(filepath):
        print(f"Không tìm thấy file: {filepath}")
        return [], []

    x, y, theta = 0.0, 0.0, 0.0
    last_t, last_el, last_er = None, None, None

    keyframes.append([x, y, theta])
    last_kx, last_ky, last_kth = x, y, theta

    KF_DIST_THRESHOLD = 15.0
    KF_YAW_THRESHOLD = math.radians(20)

    with open(filepath, 'r', encoding='utf-8') as f:
        for line in f:
            if not line.strip(): continue
            parts = line.strip().split(',')

            data = {}
            for part in parts:
                if ':' in part:
                    try:
                        k, v = part.split(':', 1)
                        data[k] = float(v)
                    except ValueError:
                        pass

            if all(k in data for k in ['T', 'EL', 'ER', 'GZ', 'SL', 'SR']):
                if last_t is None:
                    last_t, last_el, last_er = data['T'], data['EL'], data['ER']
                    continue

                dt = (data['T'] - last_t) / 1000.0
                if dt <= 0: dt = 0.001

                del_el = data['EL'] - last_el
                del_er = data['ER'] - last_er

                if data['SL'] < 0: del_el = -del_el
                if data['SR'] < 0: del_er = -del_er

                dist_C = ((del_el + del_er) * CM_PER_TICK) / 2.0
                d_theta = (data['GZ'] * math.pi / 180.0) * YAW_CALIBRATION * dt

                theta = wrap_angle(theta + d_theta)
                x += dist_C * math.cos(theta)
                y += dist_C * math.sin(theta)

                d_dist = math.hypot(x - last_kx, y - last_ky)
                d_yaw = abs(wrap_angle(theta - last_kth))

                if d_dist > KF_DIST_THRESHOLD or d_yaw > KF_YAW_THRESHOLD:
                    new_idx = len(keyframes)
                    old_idx = new_idx - 1

                    c, s = math.cos(last_kth), math.sin(last_kth)
                    dx_g = x - last_kx
                    dy_g = y - last_ky

                    dx_loc = dx_g * c + dy_g * s
                    dy_loc = -dx_g * s + dy_g * c
                    dth_loc = wrap_angle(theta - last_kth)

                    odom_edges.append((old_idx, new_idx, dx_loc, dy_loc, dth_loc))
                    keyframes.append([x, y, theta])

                    last_kx, last_ky, last_kth = x, y, theta

                last_t, last_el, last_er = data['T'], data['EL'], data['ER']

    return keyframes, odom_edges

def detect_loop_closures(keyframes):
    loop_edges = []
    SEARCH_RADIUS = 15.0
    MIN_NODES_APART = 20

    for j in range(MIN_NODES_APART, len(keyframes)):
        nj = keyframes[j]
        min_dist = SEARCH_RADIUS
        best_i = -1

        for i in range(0, j - MIN_NODES_APART):
            ni = keyframes[i]
            dist = math.hypot(nj[0] - ni[0], nj[1] - ni[1])
            if dist < min_dist:
                min_dist = dist
                best_i = i

        if best_i != -1:
            i = best_i
            ni = keyframes[i]

            dth_raw = wrap_angle(nj[2] - ni[2])
            dth_loc = dth_raw

            if abs(dth_raw) < math.radians(30):
                dth_loc = 0.0
            elif abs(dth_raw) > math.radians(150):
                dth_loc = np.pi

            loop_edges.append((i, j, 0.0, 0.0, dth_loc))
            print(f"[Loop Closure] Móc nối Node {i} với Node {j}")

    return loop_edges

def pose_graph_optimization(keyframes, odom_edges, loop_edges):
    if len(keyframes) <= 1: return keyframes

    def error_function(vars):
        def get_node(idx):
            if idx == 0: return np.array([0.0, 0.0, 0.0])
            i_var = (idx - 1) * 3
            return vars[i_var:i_var+3]

        errs = []
        for (i, j, dx, dy, dth) in odom_edges:
            ni, nj = get_node(i), get_node(j)

            c, s = np.cos(ni[2]), np.sin(ni[2])
            R_T = np.array([[c, s], [-s, c]])
            dp_meas = np.array([dx, dy])
            dp_est = R_T.dot(nj[0:2] - ni[0:2])

            errs.extend(dp_est - dp_meas)
            errs.append(wrap_angle(nj[2] - ni[2] - dth))

        for (i, j, dx, dy, dth) in loop_edges:
            ni, nj = get_node(i), get_node(j)
            c, s = np.cos(ni[2]), np.sin(ni[2])
            R_T = np.array([[c, s], [-s, c]])
            dp_meas = np.array([dx, dy])
            dp_est = R_T.dot(nj[0:2] - ni[0:2])

            errs.extend((dp_est - dp_meas) * 3.0)
            errs.append(wrap_angle(nj[2] - ni[2] - dth) * 3.0)

        return errs

    init_vars = np.array(keyframes[1:]).flatten()

    n_vars = len(init_vars)
    n_res = (len(odom_edges) + len(loop_edges)) * 3
    A = lil_matrix((n_res, n_vars), dtype=int)

    row_idx = 0
    for (i, j, dx, dy, dth) in odom_edges + loop_edges:
        for node_idx in (i, j):
            if node_idx > 0:
                v_idx = (node_idx - 1) * 3
                A[row_idx:row_idx+3, v_idx:v_idx+3] = 1
        row_idx += 3

    print("Graph Optimization: Đang chà phẳng đồ thị và đứt gãy...")
    res = least_squares(error_function, init_vars, jac_sparsity=A, verbose=1)

    opt_nodes = [np.array([0.0, 0.0, 0.0])]
    for i in range(len(keyframes) - 1):
        opt_nodes.append(res.x[i*3:i*3+3])

    return opt_nodes

def plot_slam_result(raw_nodes, opt_nodes):
    raw_x = [n[0] for n in raw_nodes]
    raw_y = [n[1] for n in raw_nodes]

    opt_x = [n[0] for n in opt_nodes]
    opt_y = [n[1] for n in opt_nodes]

    plt.figure(figsize=(12, 8))

    plt.plot(raw_x, raw_y, 'b--', label='Map thô (Raw Odometry/EKF)', alpha=0.6)
    plt.plot(opt_x, opt_y, 'r-', linewidth=2, label='Optmized SLAM (Pose Graph + Loop Closure)')

    plt.plot(opt_x[0], opt_y[0], 'gs', markersize=10, label='Origin (Start/End)')

    plt.title('Thuật toán SLAM: Pose Graph Optimization')
    plt.xlabel('X (cm)')
    plt.ylabel('Y (cm)')
    plt.gca().set_aspect('equal', adjustable='box')
    plt.grid(True, linestyle=':')
    plt.legend()
    plt.show()

if __name__ == '__main__':
    csv_file = 'esp32_map_data.csv'

    print("1. Parsing và xây dựng Node Graph...")
    nodes, odom_edges = load_and_estimate_odometry(csv_file)

    if len(nodes) < 5:
        print("Dữ liệu quá ít để chạy SLAM!")
        exit(0)

    print(f"-> Tạo thành công {len(nodes)} Robot Nodes.")

    print("2. Tìm kiếm vòng lặp (Loop Closure Detection)...")
    loop_edges = detect_loop_closures(nodes)

    print("3. Tối ưu hóa Pose Graph (Căng bản đồ)...")
    optimized_nodes = pose_graph_optimization(nodes, odom_edges, loop_edges)

    print("4. Sinh hình ảnh...")
    plot_slam_result(nodes, optimized_nodes)