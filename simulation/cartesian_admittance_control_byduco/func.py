import pinocchio as pin
import numpy as np
import utils
import os

class Robot:
    def __init__(self, model, data, urdf_path='./model/duco_gcr3_618.urdf'):
        self.mj_model = model
        self.mj_data = data
        self.urdf_path = urdf_path
        
        self.model = pin.buildModelFromUrdf(self.urdf_path)
        self.data = self.model.createData()
        
        if self.model.existFrame("link_6"):
            self.ee_frame_id = self.model.getFrameId("link_6")
        else:
            self.ee_frame_id = self.model.nframes - 1

    def _get_q_v(self):
        q = np.array(self.mj_data.qpos[:])
        v = np.array(self.mj_data.qvel[:])
        return q, v

    def mass_matrix(self):
        q, _ = self._get_q_v()
        pin.crba(self.model, self.data, q)
        M = self.data.M
        M_full = np.triu(M) + np.triu(M, 1).T
        return M_full.tolist()

    def jacobian(self):
        q, _ = self._get_q_v()
        pin.computeJointJacobians(self.model, self.data, q)
        J = pin.getFrameJacobian(self.model, self.data, self.ee_frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return J.tolist()

    def jacobian_dot(self):
        q, v = self._get_q_v()
        pin.computeJointJacobiansTimeVariation(self.model, self.data, q, v)
        dJ = pin.getFrameJacobianTimeVariation(self.model, self.data, self.ee_frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        return dJ.tolist()

    def coriolis(self):
        q, v = self._get_q_v()
        C = pin.computeCoriolisMatrix(self.model, self.data, q, v)
        tau_coriolis = C @ v
        return tau_coriolis

    def gravity_torque(self):
        q, _ = self._get_q_v()
        g = pin.computeGeneralizedGravity(self.model, self.data, q)
        return g

    def fk(self):
        q, _ = self._get_q_v()
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        oMf = self.data.oMf[self.ee_frame_id]
        
        position = oMf.translation.tolist()
        rotation = oMf.rotation.tolist()
        return rotation, position

    def ik(self, q_init, target_pos, target_rot, eps=1e-4, max_iter=1000, dt=0.1, damp=1e-4):
        q = q_init.copy()
        target_se3 = pin.SE3(target_rot, target_pos)
        
        for i in range(max_iter):
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)
            
            # 1. 计算 Local Frame 下的误差
            dmf = self.data.oMf[self.ee_frame_id]
            err_se3 = dmf.actInv(target_se3)
            err = pin.log(err_se3).vector # Log map 在大误差下收敛性更好
            
            if np.linalg.norm(err) < eps:
                return q
                
            # 2. 计算 Local Jacobian
            J = pin.computeFrameJacobian(self.model, self.data, q, self.ee_frame_id, pin.ReferenceFrame.LOCAL)
            
            # 3. 求解 (Damped Least Squares)
            # 增加 try-except 防止极端情况下的矩阵不可逆
            try:
                H = J.T @ J + damp * np.eye(self.model.nv)
                g = J.T @ err
                dq = np.linalg.solve(H, g)
            except np.linalg.LinAlgError:
                print("IK Solver failed to invert matrix")
                return []

            q = pin.integrate(self.model, q, dq * dt)
            
        return []