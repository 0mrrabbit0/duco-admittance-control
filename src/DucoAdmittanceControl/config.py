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

    # Compliance Mask: Enable/Disable admittance for each axis [x, y, z, rx, ry, rz]
    # 1 = Enabled (compliant), 0 = Disabled (rigid, follows reference exactly)
    # Example: [1,0,0,0,0,0] = only X-axis compliant
    # Example: [1,1,1,0,0,0] = only translation compliant, rotation rigid
    compliance_mask: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])

    # --- Sensor ---
    deadband_force: float = 1.0  # N
    deadband_torque: float = 0.2 # Nm
    filter_alpha: float = 0.1    # 0.0=Frozen, 1.0=Raw

    # 6x6 Matrix: F_tool = Matrix @ F_sensor
    # Sensor mounting: sensor_X -> tool_Y, sensor_Y -> tool_X, sensor_Z -> tool_Z
    # Signs may need adjustment based on sensor orientation
    sensor_calibration_matrix: List[List[float]] = field(default_factory=lambda: [
        [0.0, -1.0, 0.0, 0.0, 0.0, 0.0],   # Fx_wobj = -Fy_sensor
        [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0],   # Fy_wobj = -Fx_sensor
        [0.0, 0.0, -1.0, 0.0, 0.0, 0.0],   # Fz_wobj = -Fz_sensor
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],    # Tx_wobj = Tx_sensor
        [0.0, 0.0, 0.0, 0.0, -1.0, 0.0],   # Ty_wobj = -Ty_sensor
        [0.0, 0.0, 0.0, 0.0, 0.0, -1.0]    # Tz_wobj = -Tz_sensor
    ])

    # --- Safety ---
    max_vel_lin: float = 0.25 # m/s
    max_vel_rot: float = 0.5  # rad/s
    
    deadband_vel_lin: float = 0.0005 
    deadband_vel_rot: float = 0.001

    max_linear_deviation: float = 0.2  # m
    max_rot_deviation: float = 0.8     # rad

    def get_stiffness_array(self) -> np.ndarray:
        return np.array(self.stiffness, dtype=np.float64)

    def get_damping_array(self) -> np.ndarray:
        return np.array(self.damping, dtype=np.float64)

    def get_compliance_mask_array(self) -> np.ndarray:
        return np.array(self.compliance_mask, dtype=np.float64)
    
    def get_calibration_matrix(self) -> np.ndarray:
        return np.array(self.sensor_calibration_matrix, dtype=np.float64)