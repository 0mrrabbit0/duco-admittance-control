# Implementation Details & Design Decisions

## 1. Zero-Mass Admittance Control
**Constraint**: The robot cannot accept acceleration integration / mass matrix parameters.

**Solution**:
We utilize a pure **Stiffness-Damping** model:
$$ D \cdot v_{cmd} + K \cdot \Delta x = F_{ext} $$

Rearranging for the velocity command sent to the robot:
$$ v_{cmd} = \frac{F_{ext} - K \cdot (x_{virtual} - x_{ref})}{D} $$

This ensures that the output is purely a velocity (integrated once to position), avoiding second-order integration (acceleration) which causes instability on position-controlled robots without direct torque interface.

## 2. Angle Normalization & Safety
**Constraint**: The robot cannot accept absolute angles > 3.14 (PI). If any component ($|Rx|, |Ry|, |Rz|$) exceeds 3.14, the robot may perform a full 360-degree unwind spin.

**Solution: Spherical Projection (Magnitude Clamping)**
Instead of hard-clamping individual components (which distorts the rotation axis), we clamp the **Magnitude** of the rotation vector to 3.14.

$$ \theta = ||\vec{r}|| $$
$$ \text{if } \theta > 3.14: \quad \vec{r}_{new} = \vec{r} \cdot \frac{3.14}{\theta} $$

**Why this works**:
1.  **Guarantees Limits**: Since $|r_i| \le ||\vec{r}||$, limiting the norm to 3.14 automatically guarantees all components are $\le 3.14$.
2.  **Preserves Direction**: Scaling the vector keeps the rotation axis constant. The robot smoothly stops at the 180-degree boundary ("Spherical Wall") rather than drifting sideways.
3.  **Prevents Spins**: By never outputting a magnitude > 3.14, we avoid the singularity where the robot interprets the angle as "the long way around".

## 3. Coordinate Frame & Sensor Mapping
**Constraint**: The hardware has a known specific mapping where the physical force channels for Ty and Tz are swapped, and the Z-axis torque is inverted relative to the logical frame.

**Solution: Configurable Calibration Matrix**
Instead of hardcoded if/else fixes, we employ a standard linear algebra approach:
$$ F_{tool} = M_{calib} \cdot F_{raw} $$

The default `sensor_calibration_matrix` is pre-configured to the "Real Robot Mapping" found in experiments:
- **Linear**: Identity
- **Torque X**: Identity
- **Torque Y**: Reads from Raw Channel 5 (Swapped)
- **Torque Z**: Reads from -Raw Channel 4 (Swapped & Inverted)

This approach is mathematically rigorous and allows for easy adaptation to future sensor changes by simply updating the matrix configuration.

## 4. Architecture
- **State Pattern**: The controller maintains a `x_virtual` state. This is the "compliant proxy" that the robot follows.
- **Tool Frame Dynamics**: All stiffness/damping calculations happen in the **Tool Frame**. This is intuitive for users (e.g., "stiff in Z" means stiff along the tool's pointer, not the world Z).