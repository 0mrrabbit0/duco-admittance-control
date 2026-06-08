import sys
import os
import time
import ctypes
import csv
import numpy as np

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(CURRENT_DIR, '..', 'src'))
from DucoAdmittanceControl import DucoAdmittanceController, AdmittanceConfig

ROBOT_IP = "192.168.1.10"
ROBOT_PORT = 7003

def load_duco_lib():
    # Helper to find and load the shared library
    current_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(os.path.dirname(current_dir))
    lib_dir = os.path.join(project_root, "DucoCobotAPI_py", "share")
    lib_path = os.path.join(lib_dir, "libDucoCobotAPI.so")
    try:
        ctypes.CDLL(lib_path, mode=ctypes.RTLD_GLOBAL)
    except OSError:
        pass
    return lib_dir

def main():
    # 1. Connect
    lib_dir = load_duco_lib()
    sys.path.insert(0, lib_dir)
    try:
        import DucoCobotAPI_PY
    except ImportError:
        print("Error: Library not found.")
        return

    print(f"Connecting to {ROBOT_IP}...")
    duco = DucoCobotAPI_PY.DucoCobot(ROBOT_IP, ROBOT_PORT)
    if duco.open() != 0:
        print("Connection Failed!")
        return
    
    # 2. Setup Robot
    duco.end_teach_mode(True)
    time.sleep(0.5)
    duco.power_on(True)
    duco.enable(True)
    duco.fc_force_set_value([True]*6, [0.0]*6) # Reset internal force control
    time.sleep(1.0)

    # 3. Configure Admittance
    config = AdmittanceConfig()
    # Note: sensor_calibration_matrix is pre-configured for this robot in config.py

    # Standard Spring-Damper parameters
    config.stiffness = [100.0, 100.0, 100.0, 2.0, 2.0, 2.0]
    config.damping = [25.0, 25.0, 25.0, 5.0, 5.0, 5.0]

    # Compliance mask: enable/disable each axis [x, y, z, rx, ry, rz]
    # 1 = compliant, 0 = rigid
    config.compliance_mask = [1, 1, 1, 1, 1, 1]  # All axes enabled

    # Safety Limits
    config.max_linear_deviation = 0.25
    config.max_rot_deviation = 1.5

    controller = DucoAdmittanceController(dt=0.01, config=config)

    # 4. Sensor Calibration (Zeroing)
    print("Stabilizing...")
    time.sleep(1.0) # Wait for enable click/vibration to settle
    
    print("Zeroing Sensor (Hold still)...")
    bias_sum = np.zeros(6)
    samples = 100
    for _ in range(samples):
        bias_sum += np.array(duco.get_tcp_force(), dtype=float)
        time.sleep(0.01)
    controller.zero_force_sensor(bias_sum / samples)

    # CSV Logging Setup
    log_file = "fixed_point_debug.csv"
    log_file_path = os.path.join(CURRENT_DIR, log_file)
    print(f"Logging data to {log_file_path}...")

    # 5. Run Loop
    print("\n--- Fixed Point Admittance (Workpiece Frame) ---")

    # Use workpiece frame for all pose operations
    TOOL_NAME = ""  # Current tool
    WOBJ_NAME = ""  # Current workpiece frame

    start_pose = duco.get_tcp_pose_coord(TOOL_NAME, WOBJ_NAME)
    ref_pose = list(start_pose)
    controller.enable(start_pose)

    try:
        with open(log_file_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                "time",
                "curr_x", "curr_y", "curr_z", "curr_rx", "curr_ry", "curr_rz",
                "cmd_x", "cmd_y", "cmd_z", "cmd_rx", "cmd_ry", "cmd_rz",
                "ref_x", "ref_y", "ref_z", "ref_rx", "ref_ry", "ref_rz",
                "fx", "fy", "fz", "tx", "ty", "tz"
            ])

            start_time = time.perf_counter()

            while True:
                t_start = time.perf_counter()

                curr_pose = duco.get_tcp_pose_coord(TOOL_NAME, WOBJ_NAME)
                raw_force = duco.get_tcp_force()

                # Step: Reference is CONSTANT (Fixed Point)
                cmd_pose = controller.step(ref_pose, curr_pose, raw_force)

                # Send in workpiece frame
                duco.servol(cmd_pose.tolist(), 0.5, 1.0, [], TOOL_NAME, WOBJ_NAME, False)

                # Log data
                curr_t = t_start - start_time
                writer.writerow([
                    f"{curr_t:.4f}",
                    f"{curr_pose[0]:.4f}", f"{curr_pose[1]:.4f}", f"{curr_pose[2]:.4f}",
                    f"{curr_pose[3]:.4f}", f"{curr_pose[4]:.4f}", f"{curr_pose[5]:.4f}",
                    f"{cmd_pose[0]:.4f}", f"{cmd_pose[1]:.4f}", f"{cmd_pose[2]:.4f}",
                    f"{cmd_pose[3]:.4f}", f"{cmd_pose[4]:.4f}", f"{cmd_pose[5]:.4f}",
                    f"{ref_pose[0]:.4f}", f"{ref_pose[1]:.4f}", f"{ref_pose[2]:.4f}",
                    f"{ref_pose[3]:.4f}", f"{ref_pose[4]:.4f}", f"{ref_pose[5]:.4f}",
                    f"{raw_force[0]:.4f}", f"{raw_force[1]:.4f}", f"{raw_force[2]:.4f}",
                    f"{raw_force[3]:.4f}", f"{raw_force[4]:.4f}", f"{raw_force[5]:.4f}"
                ])

                # Rate limit (100Hz)
                time.sleep(max(0, 0.01 - (time.perf_counter() - t_start)))

    except KeyboardInterrupt:
        print("\nStopping...")
        controller.disable()
        duco.speed_stop(True)
        duco.close()

if __name__ == "__main__":
    main()
