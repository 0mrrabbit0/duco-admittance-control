import numpy as np
from .utils import integrate_rotation

class AdmittanceController:
    """
    笛卡尔空间导纳控制器 (Cartesian Admittance Controller)
    
    控制律: M * dd_e + D * d_e + K * e = F_ext
    其中 e 是 "柔性偏移量" (Compliance Error)。
    
    最终输出位姿:
    Pos_cmd = Pos_nominal + e_pos
    Ori_cmd = Integrate(Ori_nominal, e_rot_vel) 
    (注: 旋转处理简化为角速度积分叠加)
    """
    def __init__(self, M: np.ndarray, D: np.ndarray, K: np.ndarray, dt: float):
        """
        Args:
            M: 虚拟质量矩阵 (6,) 或 (6,6)
            D: 虚拟阻尼矩阵 (6,) 或 (6,6)
            K: 虚拟刚度矩阵 (6,) 或 (6,6)
            dt: 控制周期
        """
        # 参数处理，确保是矩阵形式
        self.M = np.diag(M) if M.ndim == 1 else M
        self.D = np.diag(D) if D.ndim == 1 else D
        self.K = np.diag(K) if K.ndim == 1 else K
        self.dt = dt
        
        # 预计算 M 的逆，提高实时性
        # 添加微小量防止奇异
        self.M_inv = np.linalg.inv(self.M + np.eye(6) * 1e-6)
        
        # 内部状态：偏移量(e)及其导数(de)
        # 前3维是位置偏移(XYZ)，后3维是姿态偏移(旋转向量近似)
        self.e = np.zeros(6) 
        self.de = np.zeros(6) 
        
    def reset(self):
        """重置内部状态"""
        self.e = np.zeros(6)
        self.de = np.zeros(6)

    def update(self, nominal_pos: np.ndarray, nominal_ori: np.ndarray, F_ext: np.ndarray):
        """
        更新控制器状态并计算柔性位姿。
        
        Args:
            nominal_pos: 标称/目标位置 (3,) [x, y, z] (Global Frame)
            nominal_ori: 标称/目标姿态 (3,3) 旋转矩阵 (Global Frame)
            F_ext: 测量的外部力/力矩 (6,) [Fx, Fy, Fz, Tx, Ty, Tz] (Global Frame)
                   注意：通常传感器数据在法兰坐标系，需用户先转换到基座坐标系。
        
        Returns:
            compliant_pos: 柔性位置 (3,)
            compliant_ori: 柔性姿态 (3,3) 旋转矩阵
            compliant_vel: 柔性速度 (6,) (Pos_vel, Rot_vel)
        """
        # 1. 计算加速度 dd_e
        # M * dd_e = F_ext - D * d_e - K * e
        # dd_e = M_inv * (F_ext - D * d_e - K * e)
        
        damping_force = self.D @ self.de
        stiffness_force = self.K @ self.e
        
        dd_e = self.M_inv @ (F_ext - damping_force - stiffness_force)
        
        # 2. 数值积分 (Euler Integration)
        self.de += dd_e * self.dt
        self.e += self.de * self.dt
        
        # 3. 计算输出位姿
        # 位置直接叠加偏移量
        compliant_pos = nominal_pos + self.e[:3]
        
        # 姿态叠加
        # e[3:6] 是积累的旋转向量偏移量 (Orientation Error in Rotation Vector form)
        # 或者我们直接认为 self.de[3:6] 是额外的角速度
        # 在导纳控制中，通常保持 nominal_ori 不变，让 compliance 产生相对旋转
        # Method: R_cmd = R_offset * R_nominal
        # 这里我们利用 utils 中的积分函数，将 'e' 中的旋转部分应用上去
        # 但更严谨的做法是：e 代表相对于平衡点的旋转向量。
        # R_compliant = Exp(e_rot) * R_nominal
        
        from .utils import axis_angle_to_rotation_matrix
        R_offset = axis_angle_to_rotation_matrix(self.e[3:6])
        compliant_ori = R_offset @ nominal_ori
        
        # 返回全状态
        return compliant_pos, compliant_ori, self.de
