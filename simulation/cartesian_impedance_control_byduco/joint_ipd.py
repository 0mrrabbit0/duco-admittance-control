import numpy as np
import utils

def torque_joint(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    Computes joint torques for impedance control using Pinocchio-based IK and dynamics.
    
    Args:
        robot: Instance of Robot class from func.py
        sim: MuJoCo simulation object (providing .data.qpos and .data.qvel)
        k: Stiffness gains (Kp)
        d: Damping gains (Kd)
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

    # Flatten position for pinocchio input if necessary, but func.py takes simple list or array
    # func.py: target_se3 = pin.SE3(target_rot, target_pos)
    # pin.SE3 expects rotation matrix and translation vector
    
    # Perform Inverse Kinematics using func.py's implementation
    # q serves as the initial guess
    # Ensure desired_pos is flat for pin.SE3
    q_target = robot.ik(q, desired_pos.flatten(), desired_ori)
    
    ok = False
    tau = tau_last
    
    # robot.ik returns [] on failure
    if len(q_target) > 0:
        # Get dynamic matrices
        # func.py returns list for mass_matrix, so convert to numpy
        M = np.array(robot.mass_matrix())
        
        # Calculate joint error
        q_err = q_target - q
        
        # Impedance Control Law: tau = M(q) * (Kp * e - Kd * ed) + C(q,q_dot) + G(q)
        # Assuming k and d are suitable for element-wise multiplication (diagonal gains)
        tau_acc = np.multiply(k, q_err) - np.multiply(d, qd)
        
        # Inertial term
        tau = M @ tau_acc
        
        # Add Coriolis and Gravity compensation
        # func.py methods return numpy arrays for these
        tau += robot.coriolis()
        tau += robot.gravity_torque()
        
        ok = True
        
    return tau, ok
