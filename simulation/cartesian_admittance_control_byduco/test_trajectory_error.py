import mujoco
import numpy as np
import func
from joint_ipd import torque_joint
from admittance_controller import AdmittanceController
import math

def test_traj():
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)
    robot = func.Robot(model, data)

    # Initial Config (Fixed: arm_1_joint_1 = 0)
    initial_qpos = {
        'arm_1_joint_1': 0.0,
        'arm_1_joint_2': 0,
        'arm_1_joint_3': 1.6,
        'arm_1_joint_4': 1.57,
        'arm_1_joint_5': -1.6,
        'arm_1_joint_6': 0,
    }

    for name, value in initial_qpos.items():
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qpos_adr = model.jnt_qposadr[joint_id]
        data.qpos[qpos_adr] = value

    mujoco.mj_forward(model, data)
    
    ori_init, pos_init = robot.fk()
    ori_init = np.array(ori_init)
    pos_init = np.array(pos_init)
    
    print(f"Initial Pos: {pos_init}")

    # Params
    M_adm = np.array([5, 5, 5, 1, 1, 1], dtype=np.float32) 
    K_adm = np.array([100, 100, 100, 50, 50, 50], dtype=np.float32) 
    D_adm = np.array([40, 40, 40, 5, 5, 5], dtype=np.float32)
    admit_ctrl = AdmittanceController(M_adm, D_adm, K_adm, model.opt.timestep, pos_init, ori_init)

    kj_inner = np.array([300] * 6, dtype=np.float32)
    dj_inner = np.array([20] * 6, dtype=np.float32)

    last_tau = np.zeros(model.nv)
    q_target_last = data.qpos[:].copy()
    dt = model.opt.timestep
    
    # Trajectory Params
    radius = 0.1
    center_pos = pos_init.copy()
    center_pos[0] -= radius # Start at pos_init
    
    period = 1000
    
    steps = 0
    max_steps = 2000 # 2 cycles
    
    real_traj_x = []
    real_traj_y = []
    target_traj_x = []
    target_traj_y = []
    
    print("Simulating trajectory...")
    
    while steps < max_steps:
        # Circle Target
        angle = (steps / period) * 2 * np.pi
        target_pos = center_pos.copy()
        target_pos[0] += radius * math.cos(angle)
        target_pos[1] += radius * math.sin(angle)
        
        # No Force for this test to check pure tracking
        F_ext = np.zeros(6)
        
        compliant_pos, compliant_ori, _, _ = admit_ctrl.update(target_pos, ori_init, F_ext)
        
        tau, q_target, ok = torque_joint(
            robot, data, kj_inner, dj_inner, compliant_pos, compliant_ori, last_tau,
            q_target_last, dt
        )
        
        if ok and len(q_target) > 0:
            q_target_last = q_target.copy()
        
        data.ctrl[:] = tau
        last_tau = tau.copy()
        mujoco.mj_step(model, data)
        
        # Log
        site_id = model.site("ee_site").id
        real_pos = data.site_xpos[site_id]
        
        # Debug Joint 1
        q_real_j1 = data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'arm_1_joint_1')]]
        # We don't have q_target from IK exposed here easily because torque_joint swallows it.
        # But we can infer.
        
        if steps % 100 == 0:
            print(f"Step {steps}: X={real_pos[0]:.3f}, Y={real_pos[1]:.3f}, J1_real={q_real_j1:.3f}")

        if steps > 500: # Skip startup transient
            real_traj_x.append(real_pos[0])
            real_traj_y.append(real_pos[1])
            target_traj_x.append(target_pos[0])
            target_traj_y.append(target_pos[1])
            
        steps += 1
        
    # Analysis
    real_traj_x = np.array(real_traj_x)
    real_traj_y = np.array(real_traj_y)
    target_traj_x = np.array(target_traj_x)
    target_traj_y = np.array(target_traj_y)
    
    x_range = real_traj_x.max() - real_traj_x.min()
    y_range = real_traj_y.max() - real_traj_y.min()
    target_range_x = target_traj_x.max() - target_traj_x.min()
    target_range_y = target_traj_y.max() - target_traj_y.min()
    
    print("\n--- Trajectory Analysis ---")
    print(f"Target X Range: {target_range_x:.4f} (Expected ~0.2)")
    print(f"Target Y Range: {target_range_y:.4f} (Expected ~0.2)")
    print(f"Real X Range:   {x_range:.4f}")
    print(f"Real Y Range:   {y_range:.4f}")
    
    x_error = np.mean(np.abs(real_traj_x - target_traj_x))
    y_error = np.mean(np.abs(real_traj_y - target_traj_y))
    print(f"Mean Abs X Error: {x_error:.4f}")
    print(f"Mean Abs Y Error: {y_error:.4f}")
    
    ratio = x_range / y_range if y_range > 0 else 0
    print(f"Aspect Ratio (X/Y): {ratio:.2f} (Expected 1.0 for Circle)")

if __name__ == "__main__":
    test_traj()
