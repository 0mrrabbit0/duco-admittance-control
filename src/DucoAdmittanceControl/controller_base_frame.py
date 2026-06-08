import numpy as np
import logging
from typing import Optional, List
from .config import AdmittanceConfig
from .filters import LowPassFilter
from .utils import rvec_to_matrix, matrix_to_rvec, get_orientation_error

logger = logging.getLogger("DucoAdmittance")

class DucoAdmittanceController:
    """
    Implements Mass-Free Admittance Control for Duco Cobots.
    
    This controller modifies a reference trajectory based on external forces using 
    a stiffness-damping model (D*v + K*dx = F). It includes safety features for 
    velocity saturation and spherical angle projection.
    """

    def __init__(self, dt: float, config: Optional[AdmittanceConfig] = None):
        """
        Initializes the controller.

        Args:
            dt: Control loop time step in seconds.
            config: Optional configuration instance. Defaults to standard config.
        """
        self.dt = dt
        self.config = config if config else AdmittanceConfig()
        self.enabled = False
        self.force_bias = np.zeros(6)
        self.x_virtual = np.zeros(6)  # [x, y, z, rx, ry, rz] in Base Frame
        
        # Dynamic Limit: Starts at config limit, but can expand at startup to prevent jumps.
        # It acts as a "Ratchet": It can shrink back to config limit, but restricts growth.
        self.dynamic_orientation_limit = self.config.max_orientation_angle
        
        self.force_filter = LowPassFilter(alpha=self.config.filter_alpha)
        
        logger.info(f"Admittance Controller Initialized. dt={dt}")

    def set_config(self, config: AdmittanceConfig):
        """
        Updates the configuration dynamically.

        Args:
            config: New configuration object.
        """
        self.config = config
        self.force_filter.alpha = config.filter_alpha
        # Reset dynamic limit base (it will re-expand on enable if needed)
        self.dynamic_orientation_limit = config.max_orientation_angle

    def zero_force_sensor(self, current_raw_force: List[float]):
        """
        Sets the current sensor reading as the zero bias.

        Args:
            current_raw_force: Raw 6D force/torque list [Fx, Fy, Fz, Tx, Ty, Tz].
        """
        self.force_bias = np.array(current_raw_force, dtype=np.float64)
        logger.info(f"Force sensor bias set: {np.round(self.force_bias, 3)}")

    def enable(self, current_pose: List[float]):
        """
        Enables the admittance control loop.

        Args:
            current_pose: Current robot flange pose [x, y, z, rx, ry, rz].
        """
        self.x_virtual = np.array(current_pose, dtype=np.float64)
        
        # Smart Startup: Accept current pose even if it exceeds limit to prevent jump.
        current_mag = np.linalg.norm(self.x_virtual[3:6])
        self.dynamic_orientation_limit = max(self.config.max_orientation_angle, current_mag)
        
        # Immediate clamp to dynamic limit (identity op if just set, but safe)
        self.x_virtual[3:6] = self._clamp_orientation_magnitude(self.x_virtual[3:6], self.dynamic_orientation_limit)
        
        self.force_filter.reset()
        self.enabled = True
        logger.info(f"Admittance Control ENABLED. Dynamic Limit: {self.dynamic_orientation_limit:.4f}")

    def disable(self):
        """Disables the control loop. Subsequent steps will passthrough the reference."""
        self.enabled = False
        logger.info("Admittance Control DISABLED.")

    def step(self, target_pose_ref: List[float], actual_pose: List[float], raw_sensor_force: List[float]) -> np.ndarray:
        """
        Computes the compliant target pose based on admittance dynamics.

        Args:
            target_pose_ref: Reference trajectory point [x, y, z, rx, ry, rz] in Base Frame.
            actual_pose: Current robot feedback pose (unused in open-loop admittance, kept for interface compatibility).
            raw_sensor_force: Raw 6D sensor data [Fx, Fy, Fz, Tx, Ty, Tz] in Sensor Frame.

        Returns:
            np.ndarray: The computed compliant pose [x, y, z, rx, ry, rz] to send to the robot.
        """
        if not self.enabled:
            safe_ref = np.array(target_pose_ref, dtype=np.float64)
            # Passthrough must also respect the dynamic limit to be consistent
            safe_ref[3:6] = self._clamp_orientation_magnitude(safe_ref[3:6], self.dynamic_orientation_limit)
            self.x_virtual = safe_ref
            return self.x_virtual

        target_ref = np.array(target_pose_ref, dtype=np.float64)
        
        raw_force = np.array(raw_sensor_force, dtype=np.float64)

        # Process Force
        f_tool = self._process_force_data(raw_force)
        
        # Calculate Error (Base Frame)
        R_curr = rvec_to_matrix(self.x_virtual[3:6])
        pos_error_base = self.x_virtual[0:3] - target_ref[0:3]
        rot_error_base = get_orientation_error(target_ref[3:6], self.x_virtual[3:6])
        
        # Project Error to Tool Frame
        pos_error_tool = np.dot(R_curr.T, pos_error_base)
        rot_error_tool = np.dot(R_curr.T, rot_error_base)
        error_tool = np.concatenate((pos_error_tool, rot_error_tool))

        # Admittance Dynamics: v = (F_ext - K * error) / D
        K = self.config.get_stiffness_array()
        D = self.config.get_damping_array()
        
        f_spring = K * error_tool
        v_tool = (f_tool - f_spring) / D
        
        # Apply Compliance Mask and Limits
        v_tool = v_tool * self.config.get_compliance_mask_array()
        v_tool = self._limit_velocity(v_tool)
        
        # Integration (Tool Velocity -> Base Position/Orientation)
        v_lin_base = np.dot(R_curr, v_tool[0:3])
        v_rot_base = np.dot(R_curr, v_tool[3:6])
        
        self.x_virtual[0:3] += v_lin_base * self.dt
        
        angle_mag = np.linalg.norm(v_rot_base)
        if angle_mag > 1e-9:
            axis = v_rot_base / angle_mag
            theta = angle_mag * self.dt
            R_delta = self._angle_axis_to_matrix(theta, axis)
            R_next = np.dot(R_delta, R_curr)
            
            raw_next_rvec = matrix_to_rvec(R_next)
            self.x_virtual[3:6] = self._ensure_continuity(raw_next_rvec, self.x_virtual[3:6])
        
        self._apply_safety_limits(target_ref)
        
        # Ratchet Logic: If we moved closer to the origin (smaller angle), 
        # shrink the dynamic limit down towards the config limit.
        # This allows a soft start at 3.15, but once we move to 3.10, we can't go back to 3.15.
        current_mag = np.linalg.norm(self.x_virtual[3:6])
        if current_mag < self.dynamic_orientation_limit:
            self.dynamic_orientation_limit = max(self.config.max_orientation_angle, current_mag)

        # Apply Spherical Projection with Dynamic Limit
        self.x_virtual[3:6] = self._clamp_orientation_magnitude(self.x_virtual[3:6], self.dynamic_orientation_limit)
        
        return self.x_virtual.copy()

    def _ensure_continuity(self, new_rvec: np.ndarray, old_rvec: np.ndarray) -> np.ndarray:
        """
        Selects the rotation vector representation closest to the previous state 
        to prevent jumps between +/- PI.
        """
        # Option 1: The raw vector (usually in [0, pi])
        cand1 = new_rvec
        
        # Option 2: The alternative representation (flip axis, angle = 2pi - angle)
        theta = np.linalg.norm(new_rvec)
        if theta > 1e-6:
            cand2 = new_rvec * (1.0 - 2.0 * np.pi / theta)
        else:
            cand2 = new_rvec

        dist1 = np.linalg.norm(cand1 - old_rvec)
        dist2 = np.linalg.norm(cand2 - old_rvec)
        
        return cand2 if dist2 < dist1 else cand1

    def get_command_for_robot(self) -> np.ndarray:
        """
        Returns the safe command for the robot.

        Returns:
            np.ndarray: Pose vector [x, y, z, rx, ry, rz] with normalized orientation.
        """
        return self.x_virtual.copy()

    def _process_force_data(self, raw_force: np.ndarray) -> np.ndarray:
        """
        Transforms raw sensor data to Tool Frame using calibration matrix.

        Args:
            raw_force: Raw 6D force vector.

        Returns:
            np.ndarray: Transformed, deadbanded, and filtered force vector.
        """
        f_unbiased = raw_force - self.force_bias
        
        # Matrix Transformation: F_tool = M @ F_raw
        M = self.config.get_calibration_matrix()
        f_transformed = np.dot(M, f_unbiased)
        
        # Deadband
        if np.linalg.norm(f_transformed[0:3]) < self.config.deadband_force:
            f_transformed[0:3] = 0.0
        if np.linalg.norm(f_transformed[3:6]) < self.config.deadband_torque:
            f_transformed[3:6] = 0.0
            
        return self.force_filter.update(f_transformed)

    def _limit_velocity(self, v_tool: np.ndarray) -> np.ndarray:
        """Saturates velocity vector based on configured limits."""
        v_out = v_tool.copy()
        
        # Linear Saturation
        lin_norm = np.linalg.norm(v_out[0:3])
        if lin_norm > self.config.max_vel_lin:
            v_out[0:3] *= (self.config.max_vel_lin / lin_norm)
            
        # Angular Saturation
        rot_norm = np.linalg.norm(v_out[3:6])
        if rot_norm > self.config.max_vel_rot:
            v_out[3:6] *= (self.config.max_vel_rot / rot_norm)
            
        # Low-level deadband
        if lin_norm < self.config.deadband_vel_lin:
            v_out[0:3] = 0.0
        if rot_norm < self.config.deadband_vel_rot:
            v_out[3:6] = 0.0
            
        return v_out

    def _apply_safety_limits(self, ref_pose: np.ndarray):
        """Clamps virtual pose within deviation limits and projects orientation."""
        # Linear Deviation
        diff_pos = self.x_virtual[0:3] - ref_pose[0:3]
        dist = np.linalg.norm(diff_pos)
        if dist > self.config.max_linear_deviation:
            scale = self.config.max_linear_deviation / dist
            self.x_virtual[0:3] = ref_pose[0:3] + diff_pos * scale

        # Angular Deviation
        rot_err = get_orientation_error(ref_pose[3:6], self.x_virtual[3:6])
        angle_err = np.linalg.norm(rot_err)
        if angle_err > self.config.max_rot_deviation:
            scale = self.config.max_rot_deviation / angle_err
            clamped_err = rot_err * scale
            
            R_ref = rvec_to_matrix(ref_pose[3:6])
            R_clamped_err = rvec_to_matrix(clamped_err)
            R_new = np.dot(R_clamped_err, R_ref)
            self.x_virtual[3:6] = matrix_to_rvec(R_new)
            
        # Spherical Projection removed from here, handled in step() with dynamic limit

    def _clamp_orientation_magnitude(self, rvec: np.ndarray, limit: float) -> np.ndarray:
        """
        Projects orientation vector to the surface of Configured-sphere if magnitude > Limit.

        Args:
            rvec: Rotation vector.
            limit: Magnitude limit.

        Returns:
            np.ndarray: Projected rotation vector.
        """
        theta = np.linalg.norm(rvec)
        
        if theta > limit:
            scale = limit / theta
            return rvec * scale
        return rvec

    def _angle_axis_to_matrix(self, theta, axis):
        """Helper: Rodrigues rotation formula."""
        if theta < 1e-6: return np.eye(3)
        kx, ky, kz = axis
        K = np.array([[0, -kz, ky], [kz, 0, -kx], [-ky, kx, 0]])
        return np.eye(3) + np.sin(theta)*K + (1.0-np.cos(theta))*np.dot(K,K)