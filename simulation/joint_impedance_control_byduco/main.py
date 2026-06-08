import mujoco
import mujoco.viewer
from joint_ipd import torque_joint
# from cartesian_ipd import torque_cartesian
import func
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import math

end_x = [0] * 300
end_y = [0] * 300
end_z = [0] * 300

def update_x():
    global end_x, curve_x
    end_x[:-1] = end_x[1:]
    site_id =  model.site("ee_site").id
    pose_x = data.site_xpos[site_id][0]
    end_x[-1] = pose_x
    curve_x.setData(end_x)


def update_y():
    global end_y, curve_y
    end_y[:-1] = end_y[1:]
    site_id =  model.site("ee_site").id
    pose_y = data.site_xpos[site_id][1]
    end_y[-1] = pose_y
    curve_y.setData(end_y)


def update_z():
    global end_z, curve_z
    end_z[:-1] = end_z[1:]
    site_id =  model.site("ee_site").id
    pose_z = data.site_xpos[site_id][2]
    end_z[-1] = pose_z
    curve_z.setData(end_z)


def update_xy():
    curve_xy.setData(end_x, end_y)

if __name__ == '__main__':
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)

    # Viewer setup
    viewer = mujoco.viewer.launch_passive(model, data)

    Robot = func.Robot(model, data)

    initial_qpos = {
        'arm_1_joint_1': -3.1,
        'arm_1_joint_2': 0,
        'arm_1_joint_3': 1.6,
        'arm_1_joint_4': 0,
        'arm_1_joint_5': -1.6,
        'arm_1_joint_6': 0,
    }

    for name, value in initial_qpos.items():
        # Get joint id
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        # Get qpos address
        qpos_adr = model.jnt_qposadr[joint_id]
        data.qpos[qpos_adr] = value

    mujoco.mj_forward(model, data)

    ori, pos= Robot.fk()
    ori = np.array(ori)
    pos = np.array(pos)
    print('ori:', ori)
    print('pos:', pos)

    # 定点阻抗 所以目标点保持原点不动
    desired_pos = pos.copy()
    desired_ori = ori.copy()
    # 关节空间的刚度和阻尼
    kj, dj = np.array([20] * 6, dtype=np.float32), np.array([80] * 6, dtype=np.float32)

    # 笛卡尔空间的刚度和阻尼
    kc = np.array([300, 300, 300, 600, 600, 600], dtype=np.float32)
    dc = np.array([120, 120, 120, 70, 70, 70], dtype=np.float32)

    print('C+G:', np.array(Robot.coriolis() + Robot.gravity_torque()))

    last_tau = 0
    steps = 0
    body_id = model.body("link_6").id

    app = pg.mkQApp()
    win = pg.GraphicsLayoutWidget(show=True, title="End Effector Position")
    win.resize(800, 200)
    win.setWindowTitle('End Effector Position')
    pg.setConfigOptions(antialias=True)

    timer = QtCore.QTimer()

    px = win.addPlot(title="Position-X")
    curve_x = px.plot(pen='y')
    py = win.addPlot(title="Position-Y")
    curve_y = py.plot(pen='y')
    pz = win.addPlot(title="Position-Z")
    curve_z = pz.plot(pen='y')
    circle = win.addPlot(title='Position-XY')
    curve_xy = circle.plot(pen='r')

    timer.timeout.connect(update_x)
    timer.timeout.connect(update_y)
    timer.timeout.connect(update_z)
    timer.timeout.connect(update_xy)
    timer.start(1)

    while viewer.is_running():
        desired_pos[0] = pos[0] + 0.1 * math.cos(steps / 180 * np.pi)
        desired_pos[1] = pos[1] + 0.1 * math.sin(steps / 180 * np.pi)
        # sim_ctrl = Robot.coriolis() + Robot.gravity_torque()
        tau, ok = torque_joint(Robot, data, kj, dj, desired_pos, desired_ori, last_tau)
        if 1000 <= steps < 1100:
            data.xfrc_applied[body_id][0] = 100
        else:
            data.xfrc_applied[body_id][0] = 0

        data.ctrl[:] = tau
        last_tau = tau.copy()
        mujoco.mj_step(model, data)
        steps += 1
        viewer.sync()
        app.processEvents()