import mujoco
import numpy as np
import func

def debug_mass():
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)
    robot = func.Robot(model, data)

    # Initial Config
    initial_qpos = {
        'arm_1_joint_1': 0.0,
        'arm_1_joint_2': 0,
        'arm_1_joint_3': 1.6,
        'arm_1_joint_4': 0,
        'arm_1_joint_5': -1.6,
        'arm_1_joint_6': 0,
    }

    for name, value in initial_qpos.items():
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qpos_adr = model.jnt_qposadr[joint_id]
        data.qpos[qpos_adr] = value

    mujoco.mj_forward(model, data)
    
    M = np.array(robot.mass_matrix())
    print("Mass Matrix Diagonal:")
    print(np.diag(M))
    
    G = np.array(robot.gravity_torque())
    print("\nGravity Torque:")
    print(G)
    
    print("\nJacobian Determinant (check singularity):")
    J = np.array(robot.jacobian())
    # J is 6x6
    det = np.linalg.det(J)
    print(det)
    if abs(det) < 1e-4:
        print("SINGULAR!")

if __name__ == "__main__":
    debug_mass()
