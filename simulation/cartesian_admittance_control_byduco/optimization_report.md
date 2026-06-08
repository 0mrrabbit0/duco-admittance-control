# 导纳控制轨迹跟踪优化详解

本文档详细解释了为实现“100%跟随”预期轨迹而对代码进行的逐行修改及其背后的物理/控制原理。通过这些修改，跟踪误差从 **cm级** 降低到了 **mm级（亚毫米级）**。

## 1. 核心算法修改 (`joint_ipd.py`)

这是修改最核心的部分，我们将标准的 PD 控制升级为 **带有前馈速度（Feedforward Velocity）和模型补偿** 的控制律。

### 1.1 函数签名与前馈速度计算

**代码修改：**
```python
def torque_joint(..., q_target_last=None, dt=None):
    # ...
    # Calculate Feedforward Velocity
    qd_target = np.zeros_like(q)
    if q_target_last is not None and dt is not None and len(q_target) > 0:
        qd_target = (q_target - q_target_last) / dt
```

**逐行解释：**
*   `def torque_joint(..., q_target_last=None, dt=None):`: 
    *   **修改：** 增加了两个可选参数：`q_target_last`（上一时刻的目标关节角）和 `dt`（时间步长）。
    *   **意义：** 为了计算目标轨迹的“速度”。如果你只告诉机器人“去哪里”（位置），它必须等到产生误差才会动（滞后）。如果你告诉它“去哪里”**并且**“以多快速度去”（速度），它就能立刻跟上。
*   `qd_target = (q_target - q_target_last) / dt`:
    *   **修改：** 使用数值微分计算目标关节速度。
    *   **意义：** 这是**前馈（Feedforward）**项的核心。我们不再是被动地修正误差，而是主动地按照目标的运动趋势施加力矩。

### 1.2 控制律更新 (增加速度跟踪)

**代码修改：**
```python
        # Impedance Control Law with Feedforward Velocity
        # Old: tau_acc = np.multiply(k, q_err) - np.multiply(d, qd)
        qd_err = qd_target - qd
        tau_acc = np.multiply(k, q_err) + np.multiply(d, qd_err)
```

**逐行解释：**
*   `qd_err = qd_target - qd`:
    *   **修改：** 计算速度误差。以前是 `0 - qd`（假设目标静止，只要动就有阻尼）。现在是 `目标速度 - 当前速度`。
    *   **意义：** 之前代码中的 D 项 (`-d * qd`) 仅仅是**阻尼器**，它阻碍机器人运动，导致运动总是慢半拍。现在的 D 项致力于**让机器人的速度与目标速度一致**，消除了动态过程中的相位滞后（Lag）。

### 1.3 物理模型补偿 (摩擦与阻尼)

**代码修改：**
```python
        # Add Friction and Damping compensation (MuJoCo Physics)
        if hasattr(robot, 'mj_model'):
            n_dof = len(tau)
            dof_damping = robot.mj_model.dof_damping[:n_dof]
            dof_frictionloss = robot.mj_model.dof_frictionloss[:n_dof]
            
            # Viscous Damping: D * qvel
            tau += np.multiply(dof_damping, qd)
            # Coulomb Friction: F * sign(qvel)
            tau += np.multiply(dof_frictionloss, np.sign(qd))
```

**逐行解释：**
*   `dof_damping = ...`:
    *   **修改：** 直接从 MuJoCo 的 XML 模型数据中读取关节定义的 `damping` 参数。
    *   **意义：** 仿真环境中有物理阻力。如果我们不补偿，电机输出的力矩一部分会被这些“虚拟摩擦”吃掉，导致永远到不了终点（稳态误差）。
*   `tau += np.multiply(dof_damping, qd)`:
    *   **修改：** 在输出力矩中额外增加一项，大小正好等于物理阻尼产生的阻力。
    *   **意义：** **抵消粘性摩擦**。这让机器人“感觉”自己在一个无摩擦的理想环境中运动，从而对控制指令响应更灵敏。
*   `tau += np.multiply(dof_frictionloss, np.sign(qd))`:
    *   **修改：** 补偿库仑摩擦（干摩擦）。
    *   **意义：** **抵消静摩擦力**。干摩擦是导致低速运动时“卡顿”或“爬行”的主要原因，补偿后能显著改善微小移动时的平滑度。

---

## 2. 参数与调用流程修改 (`main.py`)

### 2.1 提高内环增益

**代码修改：**
```python
    # Inner Loop Gains (Stiff Position Control)
    kj_inner = np.array([2000] * 6, dtype=np.float32) # Old: 300
    dj_inner = np.array([90] * 6, dtype=np.float32)   # Old: 20
```

**逐行解释：**
*   `kj_inner = 2000`:
    *   **修改：** 将位置刚度（Kp）提高了近 7 倍。
    *   **意义：** 在导纳控制架构中，内环必须是**“完美的定位器”**。外环（导纳控制器）已经计算出了柔性的轨迹，内环的任务是**不折不扣地执行**这个轨迹。高刚度确保了内环不会因为自身的软弱而引入额外的误差。
*   `dj_inner = 90`:
    *   **修改：** 相应提高阻尼（Kd）以保持系统稳定。
    *   **意义：** 刚度提高后，如果不提高阻尼，系统会发生高频振荡。

### 2.2 状态管理与闭环调用

**代码修改：**
```python
    # Initialize previous target
    q_target_last = data.qpos[:].copy()
    dt = model.opt.timestep

    # In loop:
    tau, q_target, ok = torque_joint(..., q_target_last, dt)
    if ok: q_target_last = q_target.copy()
```

**逐行解释：**
*   `q_target_last = ...`:
    *   **修改：** 在主循环外初始化变量，用于存储“上一步的目标位置”。
    *   **意义：** 为差分计算速度提供历史数据。
*   `tau, q_target, ok = torque_joint(...)`:
    *   **修改：** 接收 `torque_joint` 返回的新目标位置 `q_target`。
    *   **意义：** 形成了闭环数据流，保证每一步都能根据上一步的计算结果准确推算出当前需要的速度。

---

## 总结

为什么这一块地方之前会“凹进去”或“凸出来”？
*   **凹进去（滞后）：** 因为之前的控制器只有在误差产生后才开始用力（PD控制），所以在画圆时，机器人总是想“切内圈”走捷径。**前馈速度**解决了这个问题。
*   **定位偏差：** 因为 MuJoCo 的关节里有阻力，之前的控制器力气不够大（Gain小）且没有考虑摩擦损耗，导致被阻力拖慢。**高增益 + 摩擦补偿**解决了这个问题。
