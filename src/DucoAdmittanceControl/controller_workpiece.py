import numpy as np
import logging
from typing import Optional, List
from .config import AdmittanceConfig
from .filters import LowPassFilter

logger = logging.getLogger("DucoAdmittance")


class DucoAdmittanceController:
    """
    Workpiece Frame Admittance Control for Duco Cobots.

    All computations are done in the workpiece (wobj) coordinate frame.
    Force sensor XY is parallel to workpiece XY.
    Output pose is for servol which operates in workpiece frame.

    Admittance model: D * v + K * (x - x_ref) = F_ext
    Solved for velocity: v = (F_ext - K * error) / D
    """

    def __init__(self, dt: float, config: Optional[AdmittanceConfig] = None):
        """
        Initialize the controller.

        Args:
            dt: Control loop time step in seconds.
            config: Configuration parameters. Uses defaults if None.
        """
        self.dt = dt
        self.config = config if config else AdmittanceConfig()
        self.enabled = False
        self.force_bias = np.zeros(6)

        # Virtual pose in workpiece frame [x, y, z, rx, ry, rz]
        self.x_virtual = np.zeros(6)

        self.force_filter = LowPassFilter(alpha=self.config.filter_alpha)
        logger.info(f"Admittance Controller Initialized. dt={dt}")

    def set_config(self, config: AdmittanceConfig):
        """Update configuration dynamically."""
        self.config = config
        self.force_filter.alpha = config.filter_alpha

    def zero_force_sensor(self, current_raw_force: List[float]):
        """
        Set current sensor reading as zero bias.

        Args:
            current_raw_force: Raw 6D force [Fx, Fy, Fz, Tx, Ty, Tz].
        """
        self.force_bias = np.array(current_raw_force, dtype=np.float64)
        logger.info(f"Force bias set: {np.round(self.force_bias, 3)}")

    def enable(self, current_pose_wobj: List[float]):
        """
        Enable admittance control.

        Args:
            current_pose_wobj: Current pose in workpiece frame [x,y,z,rx,ry,rz].
        """
        self.x_virtual = np.array(current_pose_wobj, dtype=np.float64)
        self.force_filter.reset()
        self.enabled = True
        logger.info("Admittance Control ENABLED.")

    def disable(self):
        """Disable admittance control."""
        self.enabled = False
        logger.info("Admittance Control DISABLED.")

    def step(
        self,
        ref_pose_wobj: List[float],
        current_pose_wobj: List[float],
        raw_sensor_force: List[float]
    ) -> np.ndarray:
        """
        Compute compliant target pose.

        All inputs and outputs are in workpiece coordinate frame.

        Args:
            ref_pose_wobj: Reference pose in workpiece frame [x,y,z,rx,ry,rz].
            current_pose_wobj: Current pose in workpiece frame (for feedback if needed).
            raw_sensor_force: Raw sensor data [Fx, Fy, Fz, Tx, Ty, Tz].

        Returns:
            Target pose in workpiece frame [x,y,z,rx,ry,rz] for servol.
        """
        if not self.enabled:
            self.x_virtual = np.array(ref_pose_wobj, dtype=np.float64)
            return self.x_virtual.copy()

        ref = np.array(ref_pose_wobj, dtype=np.float64)
        raw_force = np.array(raw_sensor_force, dtype=np.float64)

        # === Step 1: Process Force ===
        # Apply bias removal, calibration matrix, deadband, and filter
        # Result is force in workpiece frame (sensor XY parallel to wobj XY)
        f_wobj = self._process_force(raw_force)

        # === Step 2: Calculate Error ===
        # Error = current virtual pose - reference pose (in workpiece frame)
        pos_error = self.x_virtual[0:3] - ref[0:3]
        rot_error = self._angle_difference(self.x_virtual[3:6], ref[3:6])
        error = np.concatenate((pos_error, rot_error))

        # === Step 3: Admittance Dynamics ===
        # v = (F_ext - K * error) / D
        K = self.config.get_stiffness_array()
        D = self.config.get_damping_array()

        spring_force = K * error
        velocity = (f_wobj - spring_force) / D

        # === Step 4: Apply Mask and Limits ===
        velocity = velocity * self.config.get_compliance_mask_array()
        velocity = self._limit_velocity(velocity)

        # === Step 5: Integrate ===
        # Simple Euler integration in workpiece frame
        self.x_virtual[0:3] += velocity[0:3] * self.dt
        self.x_virtual[3:6] += velocity[3:6] * self.dt

        # === Step 6: Safety Limits ===
        self._apply_safety_limits(ref)

        return self.x_virtual.copy()

    def _process_force(self, raw_force: np.ndarray) -> np.ndarray:
        """
        Process raw sensor force to workpiece frame force.

        Steps:
        1. Remove bias
        2. Apply calibration matrix (sensor -> workpiece axis mapping)
        3. Apply deadband
        4. Low-pass filter

        Args:
            raw_force: Raw 6D sensor reading.

        Returns:
            Processed force in workpiece frame.
        """
        # Remove bias
        f_unbiased = raw_force - self.force_bias

        # Calibration matrix: handles axis swap and sign
        # Sensor X -> Wobj Y, Sensor Y -> Wobj X, Sensor Z -> Wobj Z
        M = self.config.get_calibration_matrix()
        f_calibrated = np.dot(M, f_unbiased)

        # Deadband
        if np.linalg.norm(f_calibrated[0:3]) < self.config.deadband_force:
            f_calibrated[0:3] = 0.0
        if np.linalg.norm(f_calibrated[3:6]) < self.config.deadband_torque:
            f_calibrated[3:6] = 0.0

        return self.force_filter.update(f_calibrated)

    def _angle_difference(self, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        """
        Compute angle difference (a - b), handling wrap-around.

        For small differences, this is approximately correct.
        Each component is normalized to [-pi, pi].
        """
        diff = a - b
        # Normalize each component to [-pi, pi]
        diff = np.mod(diff + np.pi, 2 * np.pi) - np.pi
        return diff

    def _limit_velocity(self, v: np.ndarray) -> np.ndarray:
        """Saturate velocity to configured limits."""
        v_out = v.copy()

        # Linear velocity limit
        lin_norm = np.linalg.norm(v_out[0:3])
        if lin_norm > self.config.max_vel_lin:
            v_out[0:3] *= self.config.max_vel_lin / lin_norm

        # Angular velocity limit
        rot_norm = np.linalg.norm(v_out[3:6])
        if rot_norm > self.config.max_vel_rot:
            v_out[3:6] *= self.config.max_vel_rot / rot_norm

        # Velocity deadband
        if lin_norm < self.config.deadband_vel_lin:
            v_out[0:3] = 0.0
        if rot_norm < self.config.deadband_vel_rot:
            v_out[3:6] = 0.0

        return v_out

    def _apply_safety_limits(self, ref: np.ndarray):
        """Clamp virtual pose within allowed deviation from reference."""
        # Linear deviation limit
        pos_diff = self.x_virtual[0:3] - ref[0:3]
        pos_dist = np.linalg.norm(pos_diff)
        if pos_dist > self.config.max_linear_deviation:
            self.x_virtual[0:3] = ref[0:3] + pos_diff * (self.config.max_linear_deviation / pos_dist)

        # Angular deviation limit
        rot_diff = self._angle_difference(self.x_virtual[3:6], ref[3:6])
        rot_dist = np.linalg.norm(rot_diff)
        if rot_dist > self.config.max_rot_deviation:
            self.x_virtual[3:6] = ref[3:6] + rot_diff * (self.config.max_rot_deviation / rot_dist)

    def get_command(self) -> np.ndarray:
        """Get current command pose."""
        return self.x_virtual.copy()
