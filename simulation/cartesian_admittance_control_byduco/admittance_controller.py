import numpy as np
import math

class AdmittanceController:
    def __init__(self, M, D, K, dt, initial_pos, initial_ori):
        """
        Admittance Control: M * dd_x + D * d_x + K * x = F_ext
        We solve for dd_x and integrate to get compliant trajectory.
        
        Args:
            M (np.array): Mass matrix (6,) or (6,6)
            D (np.array): Damping matrix (6,) or (6,6)
            K (np.array): Stiffness matrix (6,) or (6,6)
            dt (float): Timestep
            initial_pos (np.array): Initial Position (3,)
            initial_ori (np.array): Initial Orientation (Rotation Matrix 3x3)
        """
        self.M = np.diag(M) if M.ndim == 1 else M
        self.D = np.diag(D) if D.ndim == 1 else D
        self.K = np.diag(K) if K.ndim == 1 else K
        self.dt = dt
        
        self.M_inv = np.linalg.inv(self.M)
        
        # State variables (deviation from equilibrium)
        self.e = np.zeros(6)      # Position/Orientation error (compliance)
        self.de = np.zeros(6)     # Velocity error
        
        # Reference pose (The compliant pose to be tracked)
        self.ref_pos = np.array(initial_pos)
        self.ref_ori = np.array(initial_ori) # Keeping orientation static for simplicity in this base impl
        
    def update(self, target_pos, target_ori, F_ext):
        """
        Args:
            target_pos: The nominal target position (equilibrium point)
            target_ori: The nominal target orientation
            F_ext: External wrench (6,) [Fx, Fy, Fz, Tx, Ty, Tz]
        
        Returns:
            compliant_pos, compliant_ori, compliant_vel, compliant_acc
        """
        # Equation of Motion for the deviation 'e':
        # M * dd_e + D * d_e + K * e = F_ext
        
        # dd_e = M_inv * (F_ext - D * d_e - K * e)
        
        damping_force = self.D @ self.de
        stiffness_force = self.K @ self.e
        
        acc = self.M_inv @ (F_ext - damping_force - stiffness_force)
        
        # Integrate (Euler)
        self.de += acc * self.dt
        self.e += self.de * self.dt
        
        # Compute compliant pose
        # Position: simple addition
        compliant_pos = target_pos + self.e[:3]
        
        # Orientation: simple addition to roll/pitch/yaw or similar?
        # For simplicity, let's assume small angle approximation for orientation compliance
        # or just keep orientation stiff for this demo if K_rot is high.
        # Here we just return target_ori assuming we want to decouple pos/ori or handles ori externally.
        # But to be correct, we should apply rotation e[3:6].
        compliant_ori = target_ori # Placeholder for full orientation integration
        
        # In a full SE(3) implementation, we'd map angular velocity to rotation matrix updates.
        
        return compliant_pos, compliant_ori, self.de, acc
