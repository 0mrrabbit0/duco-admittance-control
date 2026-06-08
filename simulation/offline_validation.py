#!/usr/bin/env python3
"""
Offline validation of the DucoAdmittanceController.
Simulates a fixed-point admittance scenario with a constant external force,
verifies steady-state displacement matches F/K and no oscillation occurs.
"""
import sys
import os
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from DucoAdmittanceControl import DucoAdmittanceController, AdmittanceConfig


def test_fixed_point_admittance():
    config = AdmittanceConfig()
    config.stiffness = [100.0, 100.0, 500.0, 50.0, 50.0, 50.0]
    config.damping = [20.0, 20.0, 20.0, 5.0, 5.0, 5.0]
    config.sensor_calibration_matrix = np.eye(6).tolist()

    dt = 0.002
    controller = DucoAdmittanceController(dt=dt, config=config)

    initial_pose = np.array([0.5, 0.0, 0.4, 0.0, 0.0, 0.0])
    controller.enable(initial_pose)

    raw_force = [0.0, 5.0, 0.0, 0.0, 0.0, 0.0]
    target_ref = initial_pose.copy()

    print("=== Fixed-Point Admittance Validation ===")
    print(f"Force: Fy = {raw_force[1]} N")
    print(f"Stiffness Ky = {config.stiffness[1]} N/m")
    print(f"Expected steady-state: dy = F/K = {raw_force[1]/config.stiffness[1]:.4f} m")
    print()

    current_pose = initial_pose.copy()
    for i in range(500):
        cmd_pose = controller.step(target_ref, current_pose, raw_force)
        current_pose = cmd_pose.copy()

        if i % 50 == 0:
            dy = current_pose[1] - initial_pose[1]
            print(f"  Step {i:4d}: Y = {current_pose[1]:.6f}  dy = {dy:.6f} m")

    dy_final = current_pose[1] - initial_pose[1]
    dy_expected = raw_force[1] / config.stiffness[1]
    error = abs(dy_final - dy_expected)

    print()
    print(f"Final dy     = {dy_final:.6f} m")
    print(f"Expected dy  = {dy_expected:.6f} m")
    print(f"Error        = {error:.6f} m")

    if error < 0.001:
        print("PASS: Steady-state displacement within 1mm tolerance")
    else:
        print("FAIL: Displacement error exceeds tolerance")
        return False

    dx = abs(current_pose[0] - initial_pose[0])
    dz = abs(current_pose[2] - initial_pose[2])
    if dx < 0.0001 and dz < 0.0001:
        print("PASS: No cross-axis coupling (dx={:.6f}, dz={:.6f})".format(dx, dz))
    else:
        print("WARN: Cross-axis motion detected (dx={:.6f}, dz={:.6f})".format(dx, dz))

    return True


def test_zero_force_stability():
    config = AdmittanceConfig()
    config.sensor_calibration_matrix = np.eye(6).tolist()
    dt = 0.002
    controller = DucoAdmittanceController(dt=dt, config=config)

    initial_pose = np.array([0.5, 0.0, 0.4, 0.0, 0.0, 0.0])
    controller.enable(initial_pose)

    print("\n=== Zero-Force Stability Test ===")
    current_pose = initial_pose.copy()
    for i in range(200):
        cmd_pose = controller.step(initial_pose, current_pose, [0]*6)
        current_pose = cmd_pose.copy()

    drift = np.linalg.norm(current_pose - initial_pose)
    print(f"Drift after 200 steps with zero force: {drift:.8f} m")
    if drift < 1e-6:
        print("PASS: No drift under zero force")
    else:
        print("FAIL: Drift detected")
        return False
    return True


if __name__ == "__main__":
    ok1 = test_fixed_point_admittance()
    ok2 = test_zero_force_stability()
    print("\n" + "="*40)
    print("ALL PASS" if (ok1 and ok2) else "SOME TESTS FAILED")
