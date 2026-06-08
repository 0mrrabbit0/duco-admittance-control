import numpy as np
import utils

def torque_joint(robot, sim, k, d, desired_pos, desired_ori, tau_last, q_target_last=None, dt=None):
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
        q_target_last: Previous target joint configuration (for feedforward velocity)
        dt: Time step (for feedforward velocity)
        
    Returns:
        tau: Computed torque
        q_target: The target joint configuration (for next step's history)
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
        return tau_last, q_target_last, False

    # Perform Inverse Kinematics using func.py's implementation
    q_target = robot.ik(q, desired_pos.flatten(), desired_ori)
    
    # Calculate Feedforward Velocity
    qd_target = np.zeros_like(q)
    if q_target_last is not None and dt is not None and len(q_target) > 0:
        qd_target = (q_target - q_target_last) / dt

    ok = False
    tau = tau_last
    
    # robot.ik returns [] on failure
    if len(q_target) > 0:
        # Get dynamic matrices
        M = np.array(robot.mass_matrix())
        
        # Calculate joint error
        q_err = q_target - q
        
        # Impedance Control Law with Feedforward Velocity
        # tau = M * (Kp * e + Kd * (qd_target - qd))
        qd_err = qd_target - qd
        
        tau_acc = np.multiply(k, q_err) + np.multiply(d, qd_err)
        
        # Inertial term
        tau = M @ tau_acc
        
        # Add Coriolis and Gravity compensation
        tau += robot.coriolis()
        tau += robot.gravity_torque()

        # Add Friction and Damping compensation (MuJoCo Physics)
        if hasattr(robot, 'mj_model'):
            n_dof = len(tau)
            dof_damping = robot.mj_model.dof_damping[:n_dof]
            dof_frictionloss = robot.mj_model.dof_frictionloss[:n_dof]
            
            tau += np.multiply(dof_damping, qd)
            tau += np.multiply(dof_frictionloss, np.sign(qd))
        
        ok = True
        
    return tau, q_target, ok
