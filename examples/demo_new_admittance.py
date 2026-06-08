import sys
import os
import time
import numpy as np

# Add parent directory to path to import local library
sys.path.append(os.path.join(os.path.dirname(__file__), '..', 'src'))

from DucoAdmittanceControl import DucoAdmittanceController, AdmittanceConfig

def main():
    print("=== Duco Admittance Control Demo ===")
    
    # 1. Setup Configuration
    config = AdmittanceConfig()
    
    # Configure stiffness (Low stiffness = soft/compliant)
    # [Fx, Fy, Fz, Tx, Ty, Tz]
    config.stiffness = [100.0, 100.0, 500.0, 50.0, 50.0, 50.0] 
    
    # Configure damping (High damping = viscous/slow)
    config.damping = [20.0, 20.0, 20.0, 5.0, 5.0, 5.0]
    
    # Note: Default calibration matrix already handles the Ty/Tz swap
    # You can inspect it:
    print("Using Calibration Matrix:\n", config.get_calibration_matrix())
    
    # 2. Initialize Controller
    dt = 0.002 # 500 Hz
    controller = DucoAdmittanceController(dt=dt, config=config)
    
    # 3. Simulate Robot Loop
    # Initial Pose: [x=0.5, y=0, z=0.4, rx=3.14, ry=0, rz=0]
    current_pose = np.array([0.5, 0.0, 0.4, 3.14, 0.0, 0.0])
    
    print(f"Initial Pose: {current_pose}")
    
    # Enable Control
    controller.enable(current_pose)
    
    # Simulate a loop for 2 seconds
    for i in range(100):
        # Mock Sensor Data (Simulating a push in Y direction)
        # [Fx, Fy, Fz, Tx, Ty, Tz]
        # In this demo, we assume the input is "Raw" sensor data.
        # If the matrix handles swapping, we should see correct behavior.
        raw_force = [0.0, 5.0, 0.0, 0.0, 0.0, 0.0] # 5N force in Y
        
        # Step Controller
        # Reference is kept constant here (Fixed Point Admittance)
        target_ref = np.array([0.5, 0.0, 0.4, 3.14, 0.0, 0.0])
        
        cmd_pose = controller.step(target_ref, current_pose, raw_force)
        
        # In a real robot, we would send cmd_pose to servol
        # Here we just update current_pose to simulate perfect tracking
        current_pose = cmd_pose
        
        if i % 10 == 0:
            print(f"Step {i}: Force={raw_force[1]}N -> Pose Y={current_pose[1]:.4f}m")
            
    # Disable
    controller.disable()
    print("Demo Finished.")

if __name__ == "__main__":
    main()