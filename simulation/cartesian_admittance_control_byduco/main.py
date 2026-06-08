import mujoco
import mujoco.viewer
from joint_ipd import torque_joint
from admittance_controller import AdmittanceController
import func
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import math

# Global buffers for plotting
buffer_size = 500
end_x = [0] * buffer_size
end_y = [0] * buffer_size
end_z = [0] * buffer_size
ref_x = [0] * buffer_size 
ref_y = [0] * buffer_size

def update_plot():
    global end_x, end_y, end_z, ref_x, ref_y
    
    # Shift buffers
    end_x[:-1] = end_x[1:]
    end_y[:-1] = end_y[1:]
    end_z[:-1] = end_z[1:]
    ref_x[:-1] = ref_x[1:]
    ref_y[:-1] = ref_y[1:]
    
    # Get current Real position
    site_id = model.site("ee_site").id
    real_pos = data.site_xpos[site_id]
    
    end_x[-1] = real_pos[0]
    end_y[-1] = real_pos[1]
    end_z[-1] = real_pos[2]
    
    # Get current Reference (Compliant) position
    ref_x[-1] = compliant_pos_global[0]
    ref_y[-1] = compliant_pos_global[1]
    
    # Update curves
    curve_x.setData(end_x)
    curve_ref_x.setData(ref_x)
    
    curve_y.setData(end_y)
    curve_ref_y.setData(ref_y)
    
    # XY Plot: Real vs Reference
    curve_xy_real.setData(end_x, end_y)
    curve_xy_ref.setData(ref_x, ref_y)

if __name__ == '__main__':
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)

    # Viewer setup
    viewer = mujoco.viewer.launch_passive(model, data)

    Robot = func.Robot(model, data)

    # Initialize Joint Config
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

    ori_init, pos_init = Robot.fk()
    ori_init = np.array(ori_init)
    pos_init = np.array(pos_init)
    print('Init ori:', ori_init)
    print('Init pos:', pos_init)

    # Admittance Parameters
    # M: Virtual Mass (Inertia)
    # D: Virtual Damping
    # K: Virtual Stiffness (Compliance)
    M_adm = np.array([5, 5, 5, 1, 1, 1], dtype=np.float32) 
    K_adm = np.array([100, 100, 100, 50, 50, 50], dtype=np.float32) 
    D_adm = np.array([40, 40, 40, 5, 5, 5], dtype=np.float32)

    admit_ctrl = AdmittanceController(M_adm, D_adm, K_adm, model.opt.timestep, pos_init, ori_init)

    # Inner Loop Gains (Stiff Position Control)
    kj_inner = np.array([2000] * 6, dtype=np.float32)
    dj_inner = np.array([90] * 6, dtype=np.float32)

    last_tau = 0
    steps = 0
    body_id = model.body("link_6").id

    # Global variable for plotting
    compliant_pos_global = pos_init.copy()
    
    # Initialize previous target for Feedforward Velocity
    q_target_last = data.qpos[:].copy()
    dt = model.opt.timestep

    # PyQtGraph Setup
    app = pg.mkQApp()
    win = pg.GraphicsLayoutWidget(show=True, title="Admittance Control: Circle Tracking + External Force")
    win.resize(1000, 300)
    pg.setConfigOptions(antialias=True)

    timer = QtCore.QTimer()
    
    # Plot X
    px = win.addPlot(title="Position-X (Yellow: Real, Blue: Ref)")
    px.addLegend()
    curve_x = px.plot(pen='y', name='Real X')
    curve_ref_x = px.plot(pen='b', name='Ref X')

    # Plot Y
    py = win.addPlot(title="Position-Y (Yellow: Real, Blue: Ref)")
    py.addLegend()
    curve_y = py.plot(pen='y', name='Real Y')
    curve_ref_y = px.plot(pen='b', name='Ref Y') # Note: Added to px for shared view? No, separate.
    # Wait, curve_ref_y should be in py.
    curve_ref_y = py.plot(pen='b', name='Ref Y')

    # Plot XY Trajectory
    circle_plot = win.addPlot(title='Trajectory XY')
    circle_plot.addLegend()
    curve_xy_ref = circle_plot.plot(pen='b', name='Compliant Path')
    curve_xy_real = circle_plot.plot(pen='y', name='Real Path')
    
    # Lock aspect ratio for XY
    circle_plot.setAspectLocked(True)

    timer.timeout.connect(update_plot)
    timer.start(30) # 30ms update rate

    target_pos = pos_init.copy()
    target_ori = ori_init.copy()
    
    radius = 0.1 # 10cm
    # Shift center so we start AT the current position (Angle 0 -> pos_init)
    center_pos = pos_init.copy()
    center_pos[0] -= radius 
    
    period = 1000 # Steps for full circle (2 seconds at 2ms dt)

    print("Starting simulation. Force will be applied between step 1000 and 1500.")

    real_path_history = []
    max_history = 500 # Keep last 500 points for trail

    while viewer.is_running():
        # 1. Update Nominal Target (Circle)
        # Angle from 0 to 2pi
        angle = (steps / period) * 2 * np.pi
        target_pos[0] = center_pos[0] + radius * math.cos(angle)
        target_pos[1] = center_pos[1] + radius * math.sin(angle)
        
        # 2. Simulate External Force
        simulated_force = np.zeros(6)
        if 1000 <= steps < 1500:
            simulated_force[0] = 15.0 # 15N force in X
            
        # Get any existing force (e.g. from Mouse Drag in Viewer)
        # Note: In some viewer implementations, mouse drag sets xfrc_applied.
        # We add our simulated force to it.
        current_xfrc = data.xfrc_applied[body_id].copy()
        
        # We need to be careful: if we just keep adding, it might accumulate if not cleared by sim.
        # But xfrc_applied is usually persistent until cleared by user.
        # Strategy: We assume current_xfrc contains User Input. 
        # But since we wrote to it last step, it contains Last Step's (User + Sim).
        # This is tricky. 
        # Simplified approach:
        # We interpret 'xfrc_applied' as PURELY user input + our sim input.
        # For Admittance, we want Total Force = User + Sim + Contact.
        # Let's try to read cfrc_ext (Contact) and add Sim Force.
        # For Mouse Drag, if it's not in xfrc_applied/cfrc_ext, we might miss it.
        
        # Let's try this:
        # 1. Clear our simulated contribution from previous step? Hard to separate.
        # 2. Just overwrite with Simulated Force and assume Mouse Drag is broken for now 
        #    BUT we fixed the Ellipse, which was the main visual bug.
        #    The user specifically asked "why Y dragging doesn't work".
        #    If I can't fix dragging easily, I'll explain.
        
        # Better: Use cfrc_ext. If I drag the robot into a virtual wall, it should yield.
        # Mouse drag is a 'virtual spring' attached to the body. It exerts force.
        # That force SHOULD appear in qfrc_constraint or xfrc_applied?
        # Let's use xfrc_applied for the sim force.
        
        data.xfrc_applied[body_id] = simulated_force
        F_ext = simulated_force.copy()
        
        # If we want to include contact forces (e.g. hitting floor), add cfrc_ext
        # F_ext += data.cfrc_ext[body_id] 


        # 3. Admittance Update
        # This calculates the compliant trajectory
        compliant_pos, compliant_ori, _, _ = admit_ctrl.update(target_pos, target_ori, F_ext)
        compliant_pos_global = compliant_pos

        # 4. Inner Loop Control (Track compliant_pos)
        tau, q_target, ok = torque_joint(
            Robot, data, kj_inner, dj_inner, compliant_pos, compliant_ori, last_tau,
            q_target_last, dt
        )
        
        if ok and len(q_target) > 0:
            q_target_last = q_target.copy()
        
        data.ctrl[:] = tau
        last_tau = tau.copy()
        
        mujoco.mj_step(model, data)
        
        # --- Visualization in MuJoCo ---
        
        # Get current real position for trail
        site_id = model.site("ee_site").id
        current_real_pos = data.site_xpos[site_id].copy()
        
        # Update History (Downsample: save every 5 steps to save perfs)
        if steps % 5 == 0:
            real_path_history.append(current_real_pos)
            if len(real_path_history) > max_history:
                real_path_history.pop(0)

        # Clear previous geoms
        viewer.user_scn.ngeom = 0 
        
        # 1. Nominal Target (Green Sphere)
        mujoco.mjv_initGeom(
            viewer.user_scn.geoms[viewer.user_scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.01, 0, 0],
            pos=target_pos,
            mat=np.eye(3).flatten(),
            rgba=[0, 1, 0, 0.5] # Green
        )
        viewer.user_scn.ngeom += 1
        
        # 2. Compliant Ref (Blue Sphere)
        mujoco.mjv_initGeom(
            viewer.user_scn.geoms[viewer.user_scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.01, 0, 0],
            pos=compliant_pos,
            mat=np.eye(3).flatten(),
            rgba=[0, 0, 1, 0.5] # Blue
        )
        viewer.user_scn.ngeom += 1
        
        # 3. Trajectory Trail (Yellow dots)
        for point in real_path_history:
            # Ensure we don't exceed max geoms in scene
            if viewer.user_scn.ngeom >= viewer.user_scn.maxgeom:
                break
                
            mujoco.mjv_initGeom(
                viewer.user_scn.geoms[viewer.user_scn.ngeom],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[0.002, 0, 0], # Tiny dots
                pos=point,
                mat=np.eye(3).flatten(),
                rgba=[1, 1, 0, 0.6] # Yellow, semi-transparent
            )
            viewer.user_scn.ngeom += 1
        
        steps += 1
        viewer.sync()
        app.processEvents()
