import numpy as np
import pinocchio as pin
import utils

def torque_cartesian(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    Computes joint torques for Cartesian impedance control.

    Args:
        robot: Instance of Robot class from func.py
        sim: MuJoCo simulation object (providing .data.qpos and .data.qvel)
        k: Stiffness gains (6,) [kx, ky, kz, kr, kp, ky]
        d: Damping gains (6,) [dx, dy, dz, dr, dp, dy]
        desired_pos: Target end-effector position (3x1 or 1x3)
        desired_ori: Target end-effector orientation (3x3 rotation matrix)
        tau_last: Last torque (used as fallback)

    Returns:
        tau: Computed torque
        ok: Boolean indicating success
    """
    # Get current state
    if hasattr(sim, 'data'):
        q = np.array(sim.data.qpos[:])
        qd = np.array(sim.data.qvel[:])
    else:
        q = np.array(sim.qpos[:])
        qd = np.array(sim.qvel[:])

    # Check inputs
    desired_pos = np.array(desired_pos)
    desired_ori = np.array(desired_ori)
    desired_pos, desired_ori, input_ok = utils.check_pos_ori_valid(desired_pos, desired_ori)
    if not input_ok:
        return tau_last, False

    # Get Jacobian (Local World Aligned)
    # returns 6xN matrix
    J = np.array(robot.jacobian())

    # Get current pose from forward kinematics
    # robot.fk() returns (rotation_matrix, position)
    current_rot_list, current_pos_list = robot.fk()
    current_rot = np.array(current_rot_list)
    current_pos = np.array(current_pos_list)

    # Calculate Cartesian Error
    # 1. Position Error
    pos_err = desired_pos.flatten() - current_pos

    # 2. Orientation Error
    # R_err = R_d * R_c.T (Difference rotation in world frame)
    R_err = desired_ori @ current_rot.T
    ori_err = pin.log3(R_err) # Rotation vector

    # Combined Error vector (6,)
    err_cart = np.concatenate([pos_err, ori_err])

    # Calculate Cartesian Velocity
    # v_cart = J @ qd
    v_cart = J @ qd

    # Impedance Control Law in Cartesian Space
    # F = K * (x_d - x) - D * (v)
    # We use diagonal gains for simplicity
    F_cart = np.multiply(k, err_cart) - np.multiply(d, v_cart)

    # Map Cartesian Forces to Joint Torques
    # tau = J.T @ F
    tau = J.T @ F_cart

    # Add Gravity and Coriolis Compensation
    tau += robot.gravity_torque()
    tau += robot.coriolis()

    return tau, True
