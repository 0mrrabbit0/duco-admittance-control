from dataclasses import dataclass, field
from typing import List
import numpy as np

@dataclass
class AdmittanceConfig:
    """
    Configuration parameters for the Duco Admittance Controller.
    """

    # --- Dynamics ---
    # Stiffness [Fx, Fy, Fz, Tx, Ty, Tz]. Higher = Stiffer.
    # Rotational stiffness lowered to 10.0 to ensure perceptible compliance.
    stiffness: List[float] = field(default_factory=lambda: [500.0, 500.0, 500.0, 10.0, 10.0, 10.0])

    # Damping [Fx, Fy, Fz, Tx, Ty, Tz]. Higher = More Viscous.
    damping: List[float] = field(default_factory=lambda: [50.0, 50.0, 50.0, 2.0, 2.0, 2.0])

    # Compliance Mask: 1.0 = Active, 0.0 = Rigid/Passthrough.
    compliance_mask: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])

    # --- Sensor ---
    deadband_force: float = 1.0  # N
    deadband_torque: float = 0.2 # Nm
    filter_alpha: float = 0.1    # 0.0=Frozen, 1.0=Raw

    # 6x6 Matrix: F_tool_logical = Matrix @ F_raw
    # Configured for "Real Robot" setup based on experiments:
    # UPDATED: Inverted X/Y signs based on physical verification (Motion was opposite).
    # UPDATED: Swapped Ty/Tz to match legacy 'f_physical' mapping which stabilizes rotation.
    # 1. Fx_log = -Fy_raw
    # 2. Fy_log = +Fx_raw
    # 3. Fz_log = +Fz_raw
    # 4. Tx_log = +Tx_raw
    # 5. Ty_log = -Tz_raw (Physical Z-torque drives Math Y-motion)
    # 6. Tz_log = +Ty_raw (Physical Y-torque drives Math Z-motion)
    sensor_calibration_matrix: List[List[float]] = field(default_factory=lambda: [
        [0.0, -1.0, 0.0, 0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, -1.0], # Ty_log = -Tz_raw
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0]  # Tz_log = +Ty_raw
    ])

    # --- Safety ---
    max_vel_lin: float = 0.25 # m/s
    max_vel_rot: float = 0.5  # rad/s
    
    deadband_vel_lin: float = 0.0005 
    deadband_vel_rot: float = 0.001

    max_linear_deviation: float = 0.2  # m
    max_rot_deviation: float = 0.8     # rad
    
    # Absolute limit for orientation vector magnitude (Spherical Wall).
    # Prevents robot from receiving > 180 deg rotation commands (unwinding).
    max_orientation_angle: float = field(default_factory=lambda: np.pi)

    def get_stiffness_array(self) -> np.ndarray:
        return np.array(self.stiffness, dtype=np.float64)

    def get_damping_array(self) -> np.ndarray:
        return np.array(self.damping, dtype=np.float64)

    def get_compliance_mask_array(self) -> np.ndarray:
        return np.array(self.compliance_mask, dtype=np.float64)
    
    def get_calibration_matrix(self) -> np.ndarray:
        return np.array(self.sensor_calibration_matrix, dtype=np.float64)