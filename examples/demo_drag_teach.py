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
    lib_dir = load_duco_lib()
    sys.path.insert(0, lib_dir)
    try:
        import DucoCobotAPI_PY
    except ImportError:
        return

    duco = DucoCobotAPI_PY.DucoCobot(ROBOT_IP, ROBOT_PORT)
    if duco.open() != 0: return
    
    duco.end_teach_mode(True)
    time.sleep(0.5)
    duco.power_on(True)
    duco.enable(True)
    duco.fc_force_set_value([True]*6, [0.0]*6)
    time.sleep(1.0)

    # Config for Dragging
    config = AdmittanceConfig()
    # Stiff "Virtual Spring" to stop drift when released, but we move the reference point when pushing.
    config.stiffness = [100.0, 100.0, 100.0, 5.0, 5.0, 5.0]
    config.damping = [25.0, 25.0, 25.0, 8.0, 8.0, 8.0]
    config.deadband_force = 1.0  # Standard deadband

    # Compliance mask: enable/disable each axis [x, y, z, rx, ry, rz]
    # 1 = compliant, 0 = rigid
    config.compliance_mask = [1, 1, 1, 1, 1, 1]  # All axes enabled

    # Large deviation allowed for dragging
    config.max_linear_deviation = 0.5
    config.max_rot_deviation = 3.14 
    
    controller = DucoAdmittanceController(dt=0.01, config=config)

    # Zero Sensor
    bias_sum = np.zeros(6)
    for _ in range(20):
        bias_sum += np.array(duco.get_tcp_force(), dtype=float)
        time.sleep(0.01)
    controller.zero_force_sensor(bias_sum / 20.0)

    # CSV Logging Setup
    log_file = "drag_teach_debug.csv"
    log_file_path = os.path.join(CURRENT_DIR, log_file)
    print(f"Logging data to {log_file_path}...")

    print("\n--- Drag Teaching Mode (Workpiece Frame) ---")
    print("Push to move. Release to stop.")

    # Use get_tcp_pose_coord to get pose in workpiece frame
    # Empty strings mean use current tool and workpiece coordinate systems
    TOOL_NAME = ""  # Current tool
    WOBJ_NAME = ""  # Current workpiece frame

    start_pose = duco.get_tcp_pose_coord(TOOL_NAME, WOBJ_NAME)
    ref_pose = list(start_pose)  # Initially reference is start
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
                t_loop = time.perf_counter()

                # Get current pose in workpiece frame
                curr_pose = duco.get_tcp_pose_coord(TOOL_NAME, WOBJ_NAME)
                raw_force = duco.get_tcp_force()

                # --- Logic: Interactive Reference Update ---
                # Check interaction magnitude (using raw force for simple thresholding)
                f_mag = np.linalg.norm(np.array(raw_force[:3]) - controller.force_bias[:3])

                if f_mag > 2.0:  # If interacting
                    # Move Reference to Current Pose -> Neutralizes Spring Force
                    # Behavior becomes purely Damping (Viscous Drag)
                    ref_pose = list(curr_pose)

                # Step - all in workpiece frame
                cmd_pose = controller.step(ref_pose, curr_pose, raw_force)

                # servol with same tool and workpiece frame
                duco.servol(cmd_pose.tolist(), 1.5, 3.0, [], TOOL_NAME, WOBJ_NAME, False)

                # Log data
                curr_t = t_loop - start_time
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

                time.sleep(max(0, 0.01 - (time.perf_counter() - t_loop)))

    except KeyboardInterrupt:
        print("\nStopping...")
        controller.disable()
        duco.speed_stop(True)
        duco.close()

if __name__ == "__main__":
    main()
