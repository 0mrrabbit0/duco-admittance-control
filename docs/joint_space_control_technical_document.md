# 关节空间阻抗控制与导纳控制技术文档

## 目录

1. [引言](#1-引言)
2. [关节空间阻抗控制](#2-关节空间阻抗控制)
   - 2.1 [理论基础与公式推导](#21-理论基础与公式推导)
   - 2.2 [控制律设计](#22-控制律设计)
   - 2.3 [算法伪代码](#23-算法伪代码)
   - 2.4 [MuJoCo仿真实现](#24-mujoco仿真实现)
3. [关节空间导纳控制](#3-关节空间导纳控制)
   - 3.1 [理论基础与公式推导](#31-理论基础与公式推导)
   - 3.2 [控制律设计](#32-控制律设计)
   - 3.3 [算法伪代码](#33-算法伪代码)
   - 3.4 [MuJoCo仿真实现](#34-mujoco仿真实现)
4. [对比分析](#4-对比分析)
5. [参数调节指南](#5-参数调节指南)
6. [完整仿真示例](#6-完整仿真示例)
7. [总结](#7-总结)

---

## 1. 引言

关节空间控制是机器人控制的基础方法之一。相比于笛卡尔空间控制，关节空间控制具有以下特点：

- **无奇异性问题**：不涉及雅可比矩阵求逆，不会遇到奇异点
- **计算效率高**：直接在关节空间计算，无需坐标变换
- **物理意义明确**：直接对应关节执行器的控制变量
- **适合全局运动**：关节空间规划避免笛卡尔空间的复杂性

本文档详细介绍关节空间的**阻抗控制**和**导纳控制**两种方法，从理论推导到实际代码实现。

---

## 2. 关节空间阻抗控制

### 2.1 理论基础与公式推导

#### 2.1.1 机器人动力学模型

6自由度刚体机器人的关节空间动力学方程为：

$$
\boxed{M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau + \tau_{ext}}
$$

其中：
- $q \in \mathbb{R}^6$：关节位置向量 $[q_1, q_2, q_3, q_4, q_5, q_6]^T$
- $\dot{q} \in \mathbb{R}^6$：关节速度向量
- $\ddot{q} \in \mathbb{R}^6$：关节加速度向量
- $M(q) \in \mathbb{R}^{6 \times 6}$：关节空间惯量矩阵（对称正定）
- $C(q, \dot{q}) \in \mathbb{R}^{6 \times 6}$：科里奥利和离心力矩阵
- $G(q) \in \mathbb{R}^6$：重力力矩向量
- $\tau \in \mathbb{R}^6$：关节控制力矩
- $\tau_{ext} \in \mathbb{R}^6$：外部扰动力矩

#### 2.1.2 目标阻抗模型

关节空间阻抗控制的目标是让机器人关节表现出虚拟的质量-弹簧-阻尼系统特性：

$$
\boxed{M_d \ddot{e}_q + D_d \dot{e}_q + K_d e_q = \tau_{ext}}
$$

其中：
- $e_q = q_d - q$：关节位置误差
- $\dot{e}_q = \dot{q}_d - \dot{q}$：关节速度误差
- $M_d \in \mathbb{R}^{6 \times 6}$：期望虚拟惯量矩阵（通常为对角矩阵）
- $D_d \in \mathbb{R}^{6 \times 6}$：期望虚拟阻尼矩阵
- $K_d \in \mathbb{R}^{6 \times 6}$：期望虚拟刚度矩阵

#### 2.1.3 控制律推导

**目标**：设计控制力矩 $\tau$ 使得闭环系统满足目标阻抗方程。

**Step 1**：假设期望加速度为 $\ddot{q}_d$，从机器人动力学方程可得：

$$
\tau = M(q)\ddot{q}_d + C(q, \dot{q})\dot{q} + G(q) - \tau_{ext}
$$

**Step 2**：从目标阻抗模型解出期望加速度：

$$
M_d \ddot{e}_q = \tau_{ext} - D_d \dot{e}_q - K_d e_q
$$

对于**任意动态轨迹**，误差定义为：

$$
\begin{aligned}
e_q &= q_d - q \\
\dot{e}_q &= \dot{q}_d - \dot{q} \\
\ddot{e}_q &= \ddot{q}_d - \ddot{q}
\end{aligned}
$$

从阻抗方程解出：

$$
\ddot{q}_d - \ddot{q} = M_d^{-1}(\tau_{ext} - D_d \dot{e}_q - K_d e_q)
$$

$$
\ddot{q} = \ddot{q}_d - M_d^{-1}(\tau_{ext} - D_d \dot{e}_q - K_d e_q)
$$

**Step 3**：将 $\ddot{q}$ 代入机器人动力学方程：

从 $M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau + \tau_{ext}$，得：

$$
\tau = M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) - \tau_{ext}
$$

代入 $\ddot{q}$ 的表达式：

$$
\tau = M(q)\left[\ddot{q}_d - M_d^{-1}(\tau_{ext} - D_d \dot{e}_q - K_d e_q)\right] + C(q, \dot{q})\dot{q} + G(q) - \tau_{ext}
$$

整理得：

$$
\tau = M(q)\ddot{q}_d + M(q)M_d^{-1}(K_d e_q - D_d \dot{e}_q) - M(q)M_d^{-1}\tau_{ext} + C(q, \dot{q})\dot{q} + G(q) - \tau_{ext}
$$

#### 2.1.4 简化控制律（工程实现）

在实际应用中，通常采用简化形式。

**完整形式（带前馈加速度，M-D-K三参数）**：

令 $M_d = M(q)$（虚拟惯量等于真实惯量），上式简化为：

$$
\boxed{\tau = M(q)[\ddot{q}_d + K_p e_q - K_d \dot{e}_q] + C(q, \dot{q})\dot{q} + G(q)}
$$

其中：
- $\ddot{q}_d$：前馈加速度（从期望轨迹计算）
- $K_p$：位置增益（刚度）
- $K_d$：速度增益（阻尼）

**简化形式（无前馈，D-K两参数）**：

如果期望轨迹变化缓慢或跟踪静止目标，可省略前馈项：

$$
\boxed{\tau = M(q)(K_p e_q - K_d \dot{q}) + C(q, \dot{q})\dot{q} + G(q)}
$$

**两种形式对比**：

| 特性 | 带前馈（完整） | 无前馈（简化） |
|------|--------------|--------------|
| **适用场景** | 高速动态轨迹 | 缓慢轨迹/静态定点 |
| **轨迹跟踪精度** | 高 | 中等 |
| **计算需求** | 需要 $\ddot{q}_d$ | 仅需 $e_q, \dot{q}$ |
| **参数调节** | 较复杂 | 简单直观 ✓ |
| **工程实用性** | 精密应用 | **最常用** ✓ |

**说明**：
- **前馈加速度** $\ddot{q}_d$ 可通过轨迹规划器提供，或数值微分得到
- 简化形式省略前馈，依靠高增益PD控制实现跟踪
- 大多数机器人应用使用简化形式已足够

### 2.2 控制律设计

#### 2.2.1 基于IK的关节空间阻抗控制

实际应用中，任务往往在笛卡尔空间描述（如末端位置），因此需要通过逆运动学（IK）将笛卡尔目标转换为关节目标：

**控制流程**：
```
笛卡尔目标 (x_d, R_d)
    ↓
逆运动学 IK
    ↓
关节目标 q_d
    ↓
关节误差 e_q = q_d - q
    ↓
阻抗控制律
    ↓
关节力矩 τ
```

**完整控制律**：

$$
\begin{aligned}
q_d &= \text{IK}(x_d, R_d) \\
e_q &= q_d - q \\
\ddot{q}_c &= K_p e_q - K_d \dot{q} \\
\tau &= M(q) \ddot{q}_c + C(q, \dot{q})\dot{q} + G(q)
\end{aligned}
$$

#### 2.2.2 参数矩阵选择

**对角矩阵形式（最常用）**：

$$
K_p = \text{diag}([k_{p1}, k_{p2}, k_{p3}, k_{p4}, k_{p5}, k_{p6}])
$$

$$
K_d = \text{diag}([k_{d1}, k_{d2}, k_{d3}, k_{d4}, k_{d5}, k_{d6}])
$$

**优势**：
- 各关节独立控制
- 参数调节简单
- 计算效率高（逐元素乘法）

**典型参数值**（6轴协作机器人）：
- 位置增益：$k_p = [20, 20, 20, 20, 20, 20]$ N·m/rad
- 速度增益：$k_d = [80, 80, 80, 80, 80, 80]$ N·m·s/rad

### 2.3 算法伪代码

#### 2.3.1 完整版（带前馈加速度 + 惯量加权）

```
Algorithm: Joint-Space Impedance Control (Full Version with Feedforward)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_d, ẋ_d, ẍ_d     // 期望位姿、速度、加速度（笛卡尔空间）
        K_p, K_d          // 位置增益、速度增益 (6×6 对角矩阵)
        Δt                // 控制周期
Output: τ                 // 关节力矩控制输出

State:  q_prev, q_d_prev  // 上一周期关节位置和目标位置
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  q_prev ← GetJointPosition()
2:  q_d_prev ← q_prev
3:
// 控制循环（每个周期执行）
4:  loop forever:
5:      // ═══════════════════════════════════════════════════
6:      // Step 1: 获取当前关节状态
7:      // ═══════════════════════════════════════════════════
8:      q ← GetJointPosition()              // 当前关节位置
9:
10:     // Step 2: 估计关节速度（位置差分）
11:     q̇ ← (q - q_prev) / Δt
12:     q_prev ← q
13:
14:     // ═══════════════════════════════════════════════════
15:     // Step 3: 逆运动学求解目标关节位置
16:     // ═══════════════════════════════════════════════════
17:     q_d ← InverseKinematics(q, x_d, R_d)
18:
19:     if IK_Failed(q_d):              // IK失败处理
20:         τ ← τ_last                  // 保持上次力矩
21:         goto 48
22:
23:     // ═══════════════════════════════════════════════════
24:     // Step 4: 估计期望关节速度和加速度（可选前馈）
25:     // ═══════════════════════════════════════════════════
26:     // 方法1: 通过差分估计
27:     q̇_d ← (q_d - q_d_prev) / Δt
28:     q̈_d ← (q̇_d - q̇_d_prev) / Δt    // 需要额外保存 q̇_d_prev
29:
30:     // 方法2: 通过雅可比计算（如果有 ẋ_d, ẍ_d）
31:     // J ← Jacobian(q_d)
32:     // q̇_d ← PseudoInverse(J) · ẋ_d
33:     // q̈_d ← PseudoInverse(J) · ẍ_d
34:
35:     // ═══════════════════════════════════════════════════
36:     // Step 5: 计算关节误差
37:     // ═══════════════════════════════════════════════════
38:     e_q ← q_d - q                   // 位置误差 (6,)
39:     ė_q ← q̇_d - q̇                  // 速度误差 (6,)
40:
41:     // ═══════════════════════════════════════════════════
42:     // Step 6: 计算动力学项
43:     // ═══════════════════════════════════════════════════
44:     M ← MassMatrix(q)               // 惯量矩阵 (6×6)
45:     C ← CoriolisMatrix(q, q̇)       // 科氏力矩阵 (6×6)
46:     G ← GravityVector(q)            // 重力向量 (6,)
47:
48:     // ═══════════════════════════════════════════════════
49:     // Step 7: 完整阻抗控制律（带前馈）
50:     // ═══════════════════════════════════════════════════
51:     // τ = M(q) · [q̈_d + K_p·e_q - K_d·ė_q] + C·q̇ + G
52:     τ_acc ← q̈_d + K_p ⊙ e_q - K_d ⊙ ė_q  // 期望加速度
53:
54:     // Step 8: 惯量加权
55:     τ ← M · τ_acc
56:
57:     // Step 9: 动力学补偿
58:     τ ← τ + C · q̇ + G
59:
60:     // ═══════════════════════════════════════════════════
61:     // Step 10: 更新状态并发送命令
62:     // ═══════════════════════════════════════════════════
63:     q_d_prev ← q_d
64:     SendTorqueCommand(τ)
65:     τ_last ← τ
66:     Wait(Δt)
67: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**关键说明**：

- **第7-9行**：关节速度通过位置差分估计
  - 实际机器人通常只有关节编码器，无速度传感器
  - 可选改进：低通滤波减少噪声 `q̇ = α·q̇_new + (1-α)·q̇_old`

- **第12行**：逆运动学求解
  - 使用阻尼最小二乘法（Damped Least Squares）
  - 输入当前关节作为初值，确保连续性
  - 可能失败（无解、奇异），需异常处理

- **第22-24行**：动力学项计算
  - 使用 Pinocchio 或类似库
  - 计算复杂度 $O(n)$（递归牛顿欧拉算法）

- **第28行**：对角矩阵的逐元素乘法
  - 等价于：`τ_c[i] = K_p[i] * e_q[i] - K_d[i] * q̇[i]`
  - 比矩阵乘法效率高

- **第31行**：惯量加权
  - 将加速度命令转换为力矩
  - 完整动力学模型的关键

#### 2.3.2 简化版（仅PD控制）

当计算资源受限时，可以省略惯量项：

```
Algorithm: Joint-Space Impedance Control (Simplified Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
// 省略前面相同部分 (1-19行)
...
20:     // Step 5: 计算动力学补偿项
21:     C ← CoriolisVector(q, q̇)       // 科氏力 (6,)
22:     G ← GravityVector(q)            // 重力 (6,)
23:
24:     // Step 6: 简化阻抗控制律（PD控制）
25:     τ ← K_p ⊙ e_q - K_d ⊙ q̇ + C + G
26:
27:     // Step 7: 发送力矩命令
28:     SendTorqueCommand(τ)
29:     Wait(Δt)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**对比**：

| 特性 | 完整版（带惯量加权） | 简化版（PD控制） |
|------|---------------------|-----------------|
| 计算量 | 高（需计算 $M(q)$） | 低 |
| 动态响应 | 更精确 | 较差 |
| 轨迹跟踪 | 更好 | 可接受 |
| 适用场景 | 高速运动、精密操作 | 低速运动、简单任务 |

### 2.4 MuJoCo仿真实现

#### 2.4.1 核心控制函数实现

**文件**：`joint_impedance_control_byduco/joint_ipd.py`

```python
import numpy as np
import utils

def torque_joint(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    关节空间阻抗控制力矩计算

    数学原理:
    --------
    控制律: τ = M(q) * (Kp * e_q - Kd * q̇) + C(q,q̇) + G(q)
    其中:
        e_q = q_target - q_current  (关节位置误差)
        q_target 通过 IK(x_d, R_d) 求解

    参数:
    ----
    robot : Robot实例
        包含运动学、动力学计算接口
    sim : MuJoCo仿真对象
        提供关节位置和速度
    k : np.array (6,)
        位置增益 Kp
    d : np.array (6,)
        速度增益 Kd
    desired_pos : np.array (3,)
        期望末端位置 (笛卡尔空间)
    desired_ori : np.array (3,3)
        期望末端姿态 (旋转矩阵)
    tau_last : np.array (6,)
        上一步力矩（IK失败时返回）

    返回:
    ----
    tau : np.array (6,)
        关节控制力矩
    ok : bool
        是否成功计算（IK可能失败）
    """
    # =========================================================================
    # Step 1: 获取当前关节状态
    # =========================================================================
    if hasattr(sim, 'data'):
        q = np.array(sim.data.qpos[:])   # 关节位置 (6,)
        qd = np.array(sim.data.qvel[:])  # 关节速度 (6,)
    else:
        q = np.array(sim.qpos[:])
        qd = np.array(sim.qvel[:])

    # =========================================================================
    # Step 2: 输入验证
    # =========================================================================
    desired_pos = np.array(desired_pos)
    desired_ori = np.array(desired_ori)
    desired_pos, desired_ori, input_ok = utils.check_pos_ori_valid(
        desired_pos, desired_ori
    )
    if not input_ok:
        return tau_last, False  # 输入无效，返回上次力矩

    # =========================================================================
    # Step 3: 逆运动学求解目标关节位置
    # =========================================================================
    # robot.ik() 使用 Pinocchio 的阻尼最小二乘法
    # 输入:
    #   - q: 初始猜测（当前关节位置，确保解的连续性）
    #   - desired_pos: 目标位置 [x, y, z]
    #   - desired_ori: 目标姿态 (3x3旋转矩阵)
    # 返回:
    #   - q_target: 目标关节位置 (6,)
    #   - 失败时返回空列表 []
    q_target = robot.ik(q, desired_pos.flatten(), desired_ori)

    ok = False
    tau = tau_last

    # =========================================================================
    # Step 4: IK失败处理
    # =========================================================================
    if len(q_target) == 0:
        # IK无解（目标超出工作空间、奇异点等）
        # 保持上次力矩，避免突变
        return tau, False

    # =========================================================================
    # Step 5: 计算关节位置误差
    # =========================================================================
    q_err = q_target - q  # (6,)

    # =========================================================================
    # Step 6: 获取惯量矩阵
    # =========================================================================
    # robot.mass_matrix() 使用 Pinocchio 的 CRBA 算法
    # 返回: M(q) ∈ R^{6×6}, 对称正定矩阵
    M = np.array(robot.mass_matrix())  # (6, 6)

    # =========================================================================
    # Step 7: 阻抗控制律（加速度命令）
    # =========================================================================
    # τ_acc = Kp * e_q - Kd * q̇
    # 使用 np.multiply() 实现对角矩阵的逐元素乘法
    tau_acc = np.multiply(k, q_err) - np.multiply(d, qd)  # (6,)

    # =========================================================================
    # Step 8: 惯量加权
    # =========================================================================
    # τ = M(q) @ τ_acc
    # 物理意义: 将加速度命令转换为力矩
    tau = M @ tau_acc  # (6,)

    # =========================================================================
    # Step 9: 动力学补偿
    # =========================================================================
    # robot.coriolis() 计算 C(q,q̇) @ q̇
    # robot.gravity_torque() 计算 G(q)
    tau += robot.coriolis()        # 补偿科氏力和离心力
    tau += robot.gravity_torque()  # 补偿重力

    ok = True

    return tau, ok
```

#### 2.4.2 Robot类接口说明

**文件**：`joint_impedance_control_byduco/func.py`

```python
import pinocchio as pin
import numpy as np

class Robot:
    """
    机器人运动学和动力学计算接口（基于Pinocchio）
    """

    def __init__(self, model, data, urdf_path='./model/duco_gcr3_618.urdf'):
        """
        初始化

        参数:
        ----
        model : mujoco.MjModel
            MuJoCo模型对象
        data : mujoco.MjData
            MuJoCo数据对象（提供实时关节状态）
        urdf_path : str
            URDF文件路径（用于Pinocchio建模）
        """
        self.mj_model = model
        self.mj_data = data
        self.urdf_path = urdf_path

        # 加载Pinocchio模型
        self.model = pin.buildModelFromUrdf(self.urdf_path)
        self.data = self.model.createData()

        # 获取末端执行器frame ID
        if self.model.existFrame("link_6"):
            self.ee_frame_id = self.model.getFrameId("link_6")
        else:
            self.ee_frame_id = self.model.nframes - 1

    def mass_matrix(self):
        """
        计算关节空间惯量矩阵 M(q)

        使用 Composite Rigid Body Algorithm (CRBA)

        返回:
        ----
        M : list of list (6x6)
            对称正定惯量矩阵

        数学:
        ----
        M(q) ∈ R^{n×n}, 满足:
        1. 对称性: M = M^T
        2. 正定性: x^T M x > 0, ∀x ≠ 0
        3. 有界性: λ_min I ≤ M(q) ≤ λ_max I
        """
        q, _ = self._get_q_v()
        pin.crba(self.model, self.data, q)
        M = self.data.M
        # 对称化处理（CRBA只计算上三角）
        M_full = np.triu(M) + np.triu(M, 1).T
        return M_full.tolist()

    def coriolis(self):
        """
        计算科氏力和离心力向量 C(q,q̇)q̇

        返回:
        ----
        tau_c : np.array (6,)
            科氏力矩向量

        数学:
        ----
        C(q,q̇) ∈ R^{n×n}, 满足反对称性:
        q̇^T (Ṁ - 2C) q̇ = 0
        """
        q, v = self._get_q_v()
        C = pin.computeCoriolisMatrix(self.model, self.data, q, v)
        tau_coriolis = C @ v
        return tau_coriolis

    def gravity_torque(self):
        """
        计算重力力矩向量 G(q)

        返回:
        ----
        g : np.array (6,)
            重力力矩向量

        数学:
        ----
        G(q) = ∂P(q)/∂q
        其中 P(q) 是势能
        """
        q, _ = self._get_q_v()
        g = pin.computeGeneralizedGravity(self.model, self.data, q)
        return g

    def fk(self):
        """
        正向运动学

        返回:
        ----
        rotation : list (3x3)
            末端执行器姿态（旋转矩阵）
        position : list (3,)
            末端执行器位置 [x, y, z]

        数学:
        ----
        T(q) = [R(q)  p(q)]
               [  0     1  ] ∈ SE(3)
        """
        q, _ = self._get_q_v()
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        oMf = self.data.oMf[self.ee_frame_id]

        position = oMf.translation.tolist()
        rotation = oMf.rotation.tolist()
        return rotation, position

    def ik(self, q_init, target_pos, target_rot,
           eps=1e-4, max_iter=1000, dt=0.1, damp=1e-4):
        """
        逆运动学（阻尼最小二乘法）

        参数:
        ----
        q_init : np.array (6,)
            初始关节配置（作为初值）
        target_pos : np.array (3,)
            目标位置
        target_rot : np.array (3,3)
            目标姿态（旋转矩阵）
        eps : float
            收敛阈值（位姿误差范数）
        max_iter : int
            最大迭代次数
        dt : float
            步长（积分步长）
        damp : float
            阻尼系数（正则化参数）

        返回:
        ----
        q_sol : np.array (6,) or []
            目标关节配置，失败时返回空列表

        算法:
        ----
        迭代求解:
        1. 计算当前位姿误差: e = log(T_target * T_current^{-1})
        2. 计算雅可比: J = ∂T/∂q
        3. 求解: Δq = (J^T J + λI)^{-1} J^T e
        4. 更新: q ← q ⊕ Δq (在流形上积分)
        """
        q = q_init.copy()
        target_se3 = pin.SE3(target_rot, target_pos)

        for i in range(max_iter):
            # 正向运动学
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)

            # 计算位姿误差（Local Frame）
            dmf = self.data.oMf[self.ee_frame_id]
            err_se3 = dmf.actInv(target_se3)
            err = pin.log(err_se3).vector  # 6D误差向量

            # 收敛判断
            if np.linalg.norm(err) < eps:
                return q

            # 计算Local Jacobian
            J = pin.computeFrameJacobian(
                self.model, self.data, q,
                self.ee_frame_id,
                pin.ReferenceFrame.LOCAL
            )

            # 阻尼最小二乘求解
            try:
                H = J.T @ J + damp * np.eye(self.model.nv)
                g = J.T @ err
                dq = np.linalg.solve(H, g)
            except np.linalg.LinAlgError:
                print("IK Solver failed to invert matrix")
                return []

            # 在流形上积分
            q = pin.integrate(self.model, q, dq * dt)

        # 未收敛
        return []

    def _get_q_v(self):
        """内部函数：从MuJoCo获取关节位置和速度"""
        q = np.array(self.mj_data.qpos[:])
        v = np.array(self.mj_data.qvel[:])
        return q, v
```

#### 2.4.3 完整仿真主循环

**文件**：`joint_impedance_control_byduco/main.py`

```python
import mujoco
import mujoco.viewer
from joint_ipd import torque_joint
import func
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore
import math

# =========================================================================
# 全局变量 - 绘图缓冲区
# =========================================================================
buffer_size = 300
end_x = [0] * buffer_size
end_y = [0] * buffer_size
end_z = [0] * buffer_size

# =========================================================================
# PyQtGraph更新函数
# =========================================================================
def update_x():
    global end_x, curve_x
    end_x[:-1] = end_x[1:]
    site_id = model.site("ee_site").id
    pose_x = data.site_xpos[site_id][0]
    end_x[-1] = pose_x
    curve_x.setData(end_x)

def update_y():
    global end_y, curve_y
    end_y[:-1] = end_y[1:]
    site_id = model.site("ee_site").id
    pose_y = data.site_xpos[site_id][1]
    end_y[-1] = pose_y
    curve_y.setData(end_y)

def update_z():
    global end_z, curve_z
    end_z[:-1] = end_z[1:]
    site_id = model.site("ee_site").id
    pose_z = data.site_xpos[site_id][2]
    end_z[-1] = pose_z
    curve_z.setData(end_z)

def update_xy():
    curve_xy.setData(end_x, end_y)

# =========================================================================
# 主程序
# =========================================================================
if __name__ == '__main__':
    # ---------------------------------------------------------------------
    # 1. 加载MuJoCo模型
    # ---------------------------------------------------------------------
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)

    # 启动可视化器
    viewer = mujoco.viewer.launch_passive(model, data)

    # 创建Robot实例（Pinocchio接口）
    Robot = func.Robot(model, data)

    # ---------------------------------------------------------------------
    # 2. 设置初始关节配置
    # ---------------------------------------------------------------------
    initial_qpos = {
        'arm_1_joint_1': -3.1,
        'arm_1_joint_2': 0,
        'arm_1_joint_3': 1.6,
        'arm_1_joint_4': 0,
        'arm_1_joint_5': -1.6,
        'arm_1_joint_6': 0,
    }

    for name, value in initial_qpos.items():
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qpos_adr = model.jnt_qposadr[joint_id]
        data.qpos[qpos_adr] = value

    # 初始化仿真状态
    mujoco.mj_forward(model, data)

    # ---------------------------------------------------------------------
    # 3. 获取初始末端位姿
    # ---------------------------------------------------------------------
    ori_init, pos_init = Robot.fk()
    ori_init = np.array(ori_init)
    pos_init = np.array(pos_init)
    print('Initial Orientation:\n', ori_init)
    print('Initial Position:', pos_init)

    # ---------------------------------------------------------------------
    # 4. 控制参数设置
    # ---------------------------------------------------------------------
    # 目标位姿（初始设为当前位姿）
    desired_pos = pos_init.copy()
    desired_ori = ori_init.copy()

    # 关节空间刚度和阻尼（对角增益）
    # 单位: N·m/rad (刚度), N·m·s/rad (阻尼)
    kj = np.array([20] * 6, dtype=np.float32)   # 位置增益 Kp
    dj = np.array([80] * 6, dtype=np.float32)   # 速度增益 Kd

    print('Coriolis + Gravity:',
          np.array(Robot.coriolis() + Robot.gravity_torque()))

    # ---------------------------------------------------------------------
    # 5. 仿真状态变量
    # ---------------------------------------------------------------------
    last_tau = 0
    steps = 0
    body_id = model.body("link_6").id  # 用于施加外力

    # ---------------------------------------------------------------------
    # 6. PyQtGraph可视化设置
    # ---------------------------------------------------------------------
    app = pg.mkQApp()
    win = pg.GraphicsLayoutWidget(
        show=True,
        title="Joint-Space Impedance Control - End Effector Position"
    )
    win.resize(800, 200)
    pg.setConfigOptions(antialias=True)

    timer = QtCore.QTimer()

    # 创建子图
    px = win.addPlot(title="Position-X")
    curve_x = px.plot(pen='y')

    py = win.addPlot(title="Position-Y")
    curve_y = py.plot(pen='y')

    pz = win.addPlot(title="Position-Z")
    curve_z = pz.plot(pen='y')

    circle = win.addPlot(title='Position-XY')
    curve_xy = circle.plot(pen='r')

    # 绑定更新函数
    timer.timeout.connect(update_x)
    timer.timeout.connect(update_y)
    timer.timeout.connect(update_z)
    timer.timeout.connect(update_xy)
    timer.start(1)  # 1ms更新

    # ---------------------------------------------------------------------
    # 7. 主仿真循环
    # ---------------------------------------------------------------------
    while viewer.is_running():
        # -----------------------------------------------------------------
        # 7.1 更新目标轨迹（圆周运动）
        # -----------------------------------------------------------------
        # 在XY平面上画半径10cm的圆
        angle = steps / 180 * np.pi
        desired_pos[0] = pos_init[0] + 0.1 * math.cos(angle)
        desired_pos[1] = pos_init[1] + 0.1 * math.sin(angle)

        # -----------------------------------------------------------------
        # 7.2 计算控制力矩
        # -----------------------------------------------------------------
        tau, ok = torque_joint(
            Robot, data,
            kj, dj,
            desired_pos, desired_ori,
            last_tau
        )

        # -----------------------------------------------------------------
        # 7.3 施加外部扰动力（测试阻抗特性）
        # -----------------------------------------------------------------
        if 1000 <= steps < 1100:
            # 在1000-1100步之间施加100N的X方向力
            data.xfrc_applied[body_id][0] = 100
        else:
            data.xfrc_applied[body_id][0] = 0

        # -----------------------------------------------------------------
        # 7.4 执行控制
        # -----------------------------------------------------------------
        data.ctrl[:] = tau
        last_tau = tau.copy()

        # -----------------------------------------------------------------
        # 7.5 仿真步进
        # -----------------------------------------------------------------
        mujoco.mj_step(model, data)
        steps += 1

        # -----------------------------------------------------------------
        # 7.6 同步可视化
        # -----------------------------------------------------------------
        viewer.sync()
        app.processEvents()
```

#### 2.4.4 代码详细注释说明

**关键数据流**：

```
MuJoCo仿真
    │
    ├─> data.qpos (关节位置) ─┐
    └─> data.qvel (关节速度) ─┤
                              │
                              ▼
                        Robot.ik() ──> q_target
                              │
                              ▼
                        e_q = q_target - q
                              │
                              ▼
                        τ_acc = Kp·e_q - Kd·q̇
                              │
                              ▼
                        τ = M(q)·τ_acc + C + G
                              │
                              ▼
                        data.ctrl[:] = τ
                              │
                              ▼
                        mujoco.mj_step()
```

**参数调节示例**：

```python
# 场景1: 高刚度（硬接触，精确位置控制）
kj = np.array([200] * 6)  # 高位置增益
dj = np.array([150] * 6)  # 高阻尼（避免振荡）

# 场景2: 低刚度（柔顺交互）
kj = np.array([10] * 6)   # 低位置增益
dj = np.array([40] * 6)   # 适当阻尼

# 场景3: 不同关节不同刚度
kj = np.array([50, 50, 50, 20, 20, 20])  # 前3个关节硬，后3个软
dj = np.array([80, 80, 80, 30, 30, 30])
```

---

## 3. 关节空间导纳控制

### 3.1 理论基础与公式推导

#### 3.1.1 导纳控制核心思想

导纳控制与阻抗控制**本质相同**（都基于质量-弹簧-阻尼模型），但**实现方向相反**：

- **阻抗控制**：位置误差 → 力/力矩输出
- **导纳控制**：外力输入 → 位置修正

**关节空间导纳方程**：

$$
\boxed{M_d \ddot{e}_q + D_d \dot{e}_q + K_d e_q = \tau_{ext}}
$$

其中：
- $e_q \in \mathbb{R}^6$：关节柔性偏移量（deviation）
- $\dot{e}_q \in \mathbb{R}^6$：关节速度偏移
- $\ddot{e}_q \in \mathbb{R}^6$：关节加速度偏移
- $\tau_{ext} \in \mathbb{R}^6$：外部扭矩（可通过力传感器或力矩传感器测量）

#### 3.1.2 控制架构

**双层控制结构**：

```
外层: 导纳控制器
    τ_ext ──> [导纳模型] ──> e_q ──> q_cmd = q_nominal + e_q

内层: 位置控制器
    q_cmd ──> [PID/伺服驱动] ──> τ ──> 机器人
```

**关键区别**：
- 阻抗控制直接输出力矩 $\tau$
- 导纳控制输出位置命令 $q_{cmd}$，依赖内层位置控制器

#### 3.1.3 离散时间实现

**求解方向**：从外力计算加速度，通过积分得到位置修正。

**Step 1**：计算加速度（导纳方程）

$$
\ddot{e}_q = M_d^{-1}(\tau_{ext} - D_d \dot{e}_q - K_d e_q)
$$

**Step 2**：欧拉积分（速度）

$$
\dot{e}_q[k] = \dot{e}_q[k-1] + \ddot{e}_q[k] \cdot \Delta t
$$

**Step 3**：欧拉积分（位置）

$$
e_q[k] = e_q[k-1] + \dot{e}_q[k] \cdot \Delta t
$$

**Step 4**：计算输出关节命令

$$
q_{cmd} = q_{nominal} + e_q
$$

### 3.2 控制律设计

#### 3.2.1 完整版（M-D-K三参数）

**状态空间形式**：

$$
\begin{bmatrix} \dot{e}_q \\ \ddot{e}_q \end{bmatrix} =
\begin{bmatrix} 0 & I \\ -M_d^{-1}K_d & -M_d^{-1}D_d \end{bmatrix}
\begin{bmatrix} e_q \\ \dot{e}_q \end{bmatrix} +
\begin{bmatrix} 0 \\ M_d^{-1} \end{bmatrix} \tau_{ext}
$$

**系统特性**：
- 二阶系统，具有超调和振荡
- 虚拟质量 $M_d$ 影响响应速度
- 阻尼 $D_d$ 控制超调量
- 刚度 $K_d$ 决定静态柔顺度

#### 3.2.2 简化版（D-K两参数）

省略虚拟惯量，退化为一阶系统：

$$
D_d \dot{e}_q + K_d e_q = \tau_{ext}
$$

直接求解速度：

$$
\dot{e}_q = D_d^{-1}(\tau_{ext} - K_d e_q)
$$

位置积分：

$$
e_q[k] = e_q[k-1] + \dot{e}_q[k] \cdot \Delta t
$$

**优势**：
- 计算简单（少一次积分）
- 无超调（一阶系统）
- 稳定性好

#### 3.2.3 外力测量方法

**方法1：力矩传感器**（直接测量）

$$
\tau_{ext} = \tau_{sensor}
$$

**方法2：基于模型的估计**（无传感器）

$$
\tau_{ext} = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) - \tau_{cmd}
$$

其中 $\ddot{q}$ 通过数值微分得到。

**方法3：动量观测器**

$$
\hat{\tau}_{ext} = K_o \left( p - \int_0^t (\tau_{cmd} - G(q)) \, d\tau \right)
$$

其中 $p = M(q)\dot{q}$ 是广义动量。

### 3.3 算法伪代码

#### 3.3.1 完整版（M-D-K三参数）

```
Algorithm: Joint-Space Admittance Control (Full MDK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  q_nominal         // 名义关节轨迹 (6,)
        M_d, D_d, K_d     // 虚拟惯量、阻尼、刚度 (6×6 对角矩阵)
        τ_ext             // 外部力矩测量 (6,)
        Δt                // 控制周期
Output: q_cmd             // 柔顺修正后的关节命令 (6,)

State:  e_q, ė_q          // 柔性偏移及其速度 (6,)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  M_inv ← Inverse(M_d)          // 预计算惯量矩阵的逆
2:  e_q ← [0, 0, 0, 0, 0, 0]^T    // 关节偏移量初始化
3:  ė_q ← [0, 0, 0, 0, 0, 0]^T    // 速度偏移初始化
4:
// 控制循环（每个周期执行）
5:  loop forever:
6:      // Step 1: 读取外部力矩
7:      τ_ext ← ReadTorqueSensor()   // [τ1, τ2, τ3, τ4, τ5, τ6]^T
8:
9:      // Step 2: 计算阻尼力和弹簧力
10:     τ_damping ← D_d ⊙ ė_q        // 对角矩阵逐元素乘法
11:     τ_stiffness ← K_d ⊙ e_q
12:
13:     // Step 3: 计算加速度（导纳方程）
14:     // M_d · ë_q = τ_ext - D_d · ė_q - K_d · e_q
15:     ë_q ← M_inv ⊙ (τ_ext - τ_damping - τ_stiffness)
16:
17:     // Step 4: 欧拉积分 - 速度
18:     ė_q ← ė_q + ë_q · Δt
19:
20:     // Step 5: 欧拉积分 - 位置
21:     e_q ← e_q + ė_q · Δt
22:
23:     // Step 6: 计算输出关节命令
24:     q_cmd ← q_nominal + e_q
25:
26:     // Step 7: 发送位置命令到内层控制器
27:     SendPositionCommand(q_cmd)
28:
29:     Wait(Δt)
30: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**关键说明**：

- **第7行**：外力矩测量
  - 理想：每个关节都有力矩传感器
  - 实际：可用关节电流估计 $\tau_{ext} \approx k_t i - \tau_{cmd}$
  - 或基于模型估计（见3.2.3节）

- **第10-11行**：虚拟力计算
  - 阻尼力：$\tau_d = D_d \cdot \dot{e}_q$（速度相关）
  - 弹簧力：$\tau_k = K_d \cdot e_q$（位置相关）

- **第15行**：加速度计算
  - 对角矩阵情况：`ë_q[i] = (τ_ext[i] - τ_d[i] - τ_k[i]) / M_d[i]`
  - 完整矩阵情况：需要矩阵求解（计算量大）

- **第18-21行**：二重积分
  - 速度积分：$\dot{e}_q \leftarrow \dot{e}_q + \ddot{e}_q \cdot \Delta t$
  - 位置积分：$e_q \leftarrow e_q + \dot{e}_q \cdot \Delta t$
  - 积分误差累积：建议使用龙格库塔法（RK4）

- **第24行**：位置叠加
  - 名义轨迹：$q_{nominal}$（预先规划的路径）
  - 柔性偏移：$e_q$（导纳控制器输出）
  - 最终命令：$q_{cmd} = q_{nominal} + e_q$

#### 3.3.2 简化版（D-K两参数）

```
Algorithm: Joint-Space Admittance Control (Simplified DK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  q_nominal         // 名义关节轨迹 (6,)
        D_d, K_d          // 虚拟阻尼、刚度 (6,) 对角向量
        τ_ext             // 外部力矩测量 (6,)
        Δt                // 控制周期
Output: q_cmd             // 柔顺修正后的关节命令 (6,)

State:  e_q, ė_q          // 柔性偏移及其速度 (6,)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  e_q ← [0, 0, 0, 0, 0, 0]^T
2:  ė_q ← [0, 0, 0, 0, 0, 0]^T
3:
// 控制循环（每个周期执行）
4:  loop forever:
5:      // Step 1: 读取外部力矩
6:      τ_ext ← ReadTorqueSensor()
7:
8:      // Step 2: 直接计算速度（一阶系统）
9:      // D_d · ė_q + K_d · e_q = τ_ext
10:     // ė_q = (τ_ext - K_d · e_q) / D_d
11:     for i = 1 to 6:
12:         ė_q[i] ← (τ_ext[i] - K_d[i] * e_q[i]) / D_d[i]
13:     end for
14:
15:     // Step 3: 位置积分
16:     e_q ← e_q + ė_q · Δt
17:
18:     // Step 4: 计算输出关节命令
19:     q_cmd ← q_nominal + e_q
20:
21:     // Step 5: 发送位置命令
22:     SendPositionCommand(q_cmd)
23:
24:     Wait(Δt)
25: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**优势对比**：

| 特性 | MDK完整版 | DK简化版 |
|------|-----------|----------|
| 积分次数 | 2次（速度+位置） | 1次（仅位置） |
| 速度来源 | 内部积分维护 | 直接从力计算 |
| 动态响应 | 二阶（有超调） | 一阶（无超调） |
| 稳定性 | 需要调参 | 天然稳定 |
| 计算量 | 较高 | 很低 |
| 实时性 | 较好 | 很好 |
| 推荐场景 | 高动态任务 | **大多数应用** ✓ |

### 3.4 MuJoCo仿真实现

#### 3.4.1 导纳控制器类实现

```python
import numpy as np

class JointAdmittanceController:
    """
    关节空间导纳控制器

    数学模型:
    --------
    完整版: M_d * ë_q + D_d * ė_q + K_d * e_q = τ_ext
    简化版: D_d * ė_q + K_d * e_q = τ_ext

    输出:
    ----
    q_cmd = q_nominal + e_q
    """

    def __init__(self, M, D, K, dt, use_inertia=True):
        """
        初始化导纳控制器

        参数:
        ----
        M : np.array (6,) or (6,6)
            虚拟惯量矩阵（对角元素或完整矩阵）
        D : np.array (6,) or (6,6)
            虚拟阻尼矩阵
        K : np.array (6,) or (6,6)
            虚拟刚度矩阵
        dt : float
            控制周期 (秒)
        use_inertia : bool
            是否使用完整MDK模型（False时退化为DK模型）
        """
        # 确保是矩阵形式
        self.M = np.diag(M) if M.ndim == 1 else M
        self.D = np.diag(D) if D.ndim == 1 else D
        self.K = np.diag(K) if K.ndim == 1 else K
        self.dt = dt
        self.use_inertia = use_inertia

        # 预计算惯量矩阵的逆（如果使用）
        if use_inertia:
            # 添加小量正则化，防止奇异
            self.M_inv = np.linalg.inv(self.M + np.eye(6) * 1e-8)

        # 内部状态
        self.e_q = np.zeros(6)   # 关节偏移量 [rad]
        self.de_q = np.zeros(6)  # 关节速度偏移 [rad/s]

    def update(self, q_nominal, tau_ext):
        """
        导纳控制更新

        参数:
        ----
        q_nominal : np.array (6,)
            名义关节轨迹 [rad]
        tau_ext : np.array (6,)
            外部力矩 [N·m]

        返回:
        ----
        q_cmd : np.array (6,)
            柔顺修正后的关节命令 [rad]
        de_q : np.array (6,)
            关节速度偏移（用于监控）
        dd_e_q : np.array (6,)
            关节加速度偏移（仅MDK模式）
        """
        if self.use_inertia:
            # ═════════════════════════════════════════════════════════
            # 完整MDK模型（二阶系统）
            # ═════════════════════════════════════════════════════════

            # Step 1: 计算虚拟力
            damping_torque = self.D @ self.de_q   # D * ė_q
            stiffness_torque = self.K @ self.e_q  # K * e_q

            # Step 2: 计算加速度（导纳方程）
            # M_d * ë_q = τ_ext - D * ė_q - K * e_q
            dd_e_q = self.M_inv @ (tau_ext - damping_torque - stiffness_torque)

            # Step 3: 欧拉积分 - 速度
            self.de_q += dd_e_q * self.dt

            # Step 4: 欧拉积分 - 位置
            self.e_q += self.de_q * self.dt

        else:
            # ═════════════════════════════════════════════════════════
            # 简化DK模型（一阶系统）
            # ═════════════════════════════════════════════════════════

            # Step 1: 直接求解速度
            # D * ė_q + K * e_q = τ_ext
            # ė_q = D^{-1} * (τ_ext - K * e_q)

            # 对角矩阵情况（高效）
            if np.count_nonzero(self.D - np.diag(np.diagonal(self.D))) == 0:
                # 逐元素计算
                self.de_q = (tau_ext - np.diag(self.K) * self.e_q) / np.diag(self.D)
            else:
                # 完整矩阵求解
                self.de_q = np.linalg.solve(self.D, tau_ext - self.K @ self.e_q)

            # Step 2: 位置积分
            self.e_q += self.de_q * self.dt

            dd_e_q = np.zeros(6)  # 一阶系统无加速度状态

        # ═════════════════════════════════════════════════════════════
        # 计算输出关节命令
        # ═════════════════════════════════════════════════════════════
        q_cmd = q_nominal + self.e_q

        return q_cmd, self.de_q, dd_e_q

    def reset(self):
        """重置内部状态"""
        self.e_q = np.zeros(6)
        self.de_q = np.zeros(6)
```

#### 3.4.2 外力估计器实现

```python
class TorqueEstimator:
    """
    基于模型的外部力矩估计器（用于无传感器导纳控制）

    原理:
    ----
    τ_ext = M(q)*q̈ + C(q,q̇)*q̇ + G(q) - τ_cmd
    """

    def __init__(self, robot, dt):
        """
        参数:
        ----
        robot : Robot实例
            提供动力学计算接口
        dt : float
            控制周期
        """
        self.robot = robot
        self.dt = dt

        # 状态历史（用于数值微分）
        self.qd_prev = np.zeros(6)
        self.qdd = np.zeros(6)

        # 低通滤波器参数（减少噪声）
        self.alpha = 0.2  # 滤波系数 (0-1, 越小越平滑)

    def estimate(self, q, qd, tau_cmd):
        """
        估计外部力矩

        参数:
        ----
        q : np.array (6,)
            当前关节位置
        qd : np.array (6,)
            当前关节速度
        tau_cmd : np.array (6,)
            命令力矩

        返回:
        ----
        tau_ext : np.array (6,)
            估计的外部力矩
        """
        # Step 1: 估计关节加速度（数值微分）
        qdd_raw = (qd - self.qd_prev) / self.dt
        self.qd_prev = qd.copy()

        # 低通滤波（减少微分噪声）
        self.qdd = self.alpha * qdd_raw + (1 - self.alpha) * self.qdd

        # Step 2: 计算动力学项
        M = np.array(self.robot.mass_matrix())  # M(q)
        C_qd = self.robot.coriolis()            # C(q,q̇)*q̇
        G = self.robot.gravity_torque()         # G(q)

        # Step 3: 力矩估计
        # τ_ext = M*q̈ + C*q̇ + G - τ_cmd
        tau_ext = M @ self.qdd + C_qd + G - tau_cmd

        return tau_ext
```

#### 3.4.3 完整仿真主循环

```python
import mujoco
import mujoco.viewer
from joint_ipd import torque_joint  # 内层位置控制器
import func
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore
import math

# =========================================================================
# 导入导纳控制器
# =========================================================================
from joint_admittance_controller import JointAdmittanceController, TorqueEstimator

# =========================================================================
# 全局变量 - 绘图
# =========================================================================
buffer_size = 500
real_q = [[] for _ in range(6)]    # 实际关节位置
cmd_q = [[] for _ in range(6)]     # 命令关节位置
ext_tau = [[] for _ in range(6)]   # 外部力矩

def update_plots():
    """更新所有图表"""
    global real_q, cmd_q, ext_tau

    # 获取当前状态
    q_current = np.array(data.qpos[:])

    # 更新缓冲区
    for i in range(6):
        real_q[i].append(q_current[i])
        if len(real_q[i]) > buffer_size:
            real_q[i].pop(0)

        cmd_q[i].append(q_cmd_global[i])
        if len(cmd_q[i]) > buffer_size:
            cmd_q[i].pop(0)

        ext_tau[i].append(tau_ext_global[i])
        if len(ext_tau[i]) > buffer_size:
            ext_tau[i].pop(0)

    # 更新曲线
    for i in range(6):
        curves_real[i].setData(real_q[i])
        curves_cmd[i].setData(cmd_q[i])
        curves_tau[i].setData(ext_tau[i])

# =========================================================================
# 主程序
# =========================================================================
if __name__ == '__main__':
    # ---------------------------------------------------------------------
    # 1. 加载模型
    # ---------------------------------------------------------------------
    model = mujoco.MjModel.from_xml_path('model/scene.xml')
    data = mujoco.MjData(model)
    viewer = mujoco.viewer.launch_passive(model, data)
    Robot = func.Robot(model, data)

    # ---------------------------------------------------------------------
    # 2. 初始化关节配置
    # ---------------------------------------------------------------------
    initial_qpos = {
        'arm_1_joint_1': 0.0,
        'arm_1_joint_2': 0.0,
        'arm_1_joint_3': 1.6,
        'arm_1_joint_4': 0.0,
        'arm_1_joint_5': -1.6,
        'arm_1_joint_6': 0.0,
    }

    for name, value in initial_qpos.items():
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        qpos_adr = model.jnt_qposadr[joint_id]
        data.qpos[qpos_adr] = value

    mujoco.mj_forward(model, data)

    # 获取初始位置
    q_init = np.array(data.qpos[:])
    print('Initial Joint Positions:', q_init)

    # ---------------------------------------------------------------------
    # 3. 创建导纳控制器
    # ---------------------------------------------------------------------
    # 虚拟惯量、阻尼、刚度
    M_adm = np.array([2.0, 2.0, 1.5, 0.5, 0.5, 0.3])  # kg·m²
    D_adm = np.array([40, 40, 30, 10, 10, 5])         # N·m·s/rad
    K_adm = np.array([50, 50, 40, 20, 20, 10])        # N·m/rad

    admittance_ctrl = JointAdmittanceController(
        M_adm, D_adm, K_adm,
        dt=model.opt.timestep,
        use_inertia=True  # 使用完整MDK模型
    )

    # 创建力矩估计器
    tau_estimator = TorqueEstimator(Robot, model.opt.timestep)

    # ---------------------------------------------------------------------
    # 4. 内层位置控制器参数（高增益，快速跟踪）
    # ---------------------------------------------------------------------
    kp_inner = np.array([500] * 6, dtype=np.float32)  # 高位置增益
    kd_inner = np.array([50] * 6, dtype=np.float32)   # 适当阻尼

    # ---------------------------------------------------------------------
    # 5. 仿真状态变量
    # ---------------------------------------------------------------------
    last_tau = np.zeros(6)
    steps = 0
    body_id = model.body("link_6").id

    # 全局变量（用于绘图）
    q_cmd_global = q_init.copy()
    tau_ext_global = np.zeros(6)

    # ---------------------------------------------------------------------
    # 6. PyQtGraph可视化设置
    # ---------------------------------------------------------------------
    app = pg.mkQApp()
    win = pg.GraphicsLayoutWidget(
        show=True,
        title="Joint-Space Admittance Control"
    )
    win.resize(1200, 600)
    pg.setConfigOptions(antialias=True)

    # 创建子图（6个关节 × 2行）
    curves_real = []
    curves_cmd = []
    curves_tau = []

    for i in range(6):
        # 第一行：关节位置
        p_pos = win.addPlot(title=f"Joint {i+1} Position")
        p_pos.addLegend()
        c_real = p_pos.plot(pen='y', name='Real')
        c_cmd = p_pos.plot(pen='b', name='Cmd')
        curves_real.append(c_real)
        curves_cmd.append(c_cmd)

        if i == 2:
            win.nextRow()  # 换行

    win.nextRow()

    for i in range(6):
        # 第二行：外部力矩
        p_tau = win.addPlot(title=f"Joint {i+1} Ext Torque")
        c_tau = p_tau.plot(pen='r')
        curves_tau.append(c_tau)

        if i == 2:
            win.nextRow()

    timer = QtCore.QTimer()
    timer.timeout.connect(update_plots)
    timer.start(30)  # 30ms更新

    # ---------------------------------------------------------------------
    # 7. 名义轨迹生成器
    # ---------------------------------------------------------------------
    def get_nominal_trajectory(t):
        """
        生成名义关节轨迹（示例：缓慢往复运动）

        参数:
        ----
        t : int
            时间步

        返回:
        ----
        q_nominal : np.array (6,)
            名义关节位置
        """
        q_nom = q_init.copy()
        # 第1个关节: 正弦往复
        q_nom[0] = q_init[0] + 0.3 * np.sin(2 * np.pi * t / 1000)
        return q_nom

    # ---------------------------------------------------------------------
    # 8. 主仿真循环
    # ---------------------------------------------------------------------
    print("Starting simulation...")
    print("External torque will be applied at step 500-700")

    while viewer.is_running():
        # -----------------------------------------------------------------
        # 8.1 获取当前状态
        # -----------------------------------------------------------------
        q_current = np.array(data.qpos[:])
        qd_current = np.array(data.qvel[:])

        # -----------------------------------------------------------------
        # 8.2 获取名义轨迹
        # -----------------------------------------------------------------
        q_nominal = get_nominal_trajectory(steps)

        # -----------------------------------------------------------------
        # 8.3 估计外部力矩
        # -----------------------------------------------------------------
        # 方法1: 基于模型估计（无传感器）
        tau_ext = tau_estimator.estimate(q_current, qd_current, last_tau)

        # 方法2: 模拟测量（MuJoCo的接触力）
        # 这里使用MuJoCo的xfrc_applied作为"真实"外力
        # 实际应用中需要用传感器或估计器

        # -----------------------------------------------------------------
        # 8.4 导纳控制器更新
        # -----------------------------------------------------------------
        q_cmd, de_q, dd_e_q = admittance_ctrl.update(q_nominal, tau_ext)
        q_cmd_global = q_cmd
        tau_ext_global = tau_ext

        # -----------------------------------------------------------------
        # 8.5 内层位置控制（将关节命令转为末端位姿）
        # -----------------------------------------------------------------
        # 这里需要通过FK将q_cmd转为笛卡尔目标
        # 然后使用阻抗控制器

        # 简化实现：直接用PD控制器跟踪q_cmd
        q_err = q_cmd - q_current
        tau_inner = kp_inner * q_err - kd_inner * qd_current

        # 添加动力学补偿
        tau_inner += Robot.coriolis() + Robot.gravity_torque()

        # -----------------------------------------------------------------
        # 8.6 施加外部扰动（测试柔顺性）
        # -----------------------------------------------------------------
        if 500 <= steps < 700:
            # 在关节1施加50 N·m的扰动力矩
            data.xfrc_applied[body_id][3] = 50.0  # 绕X轴力矩
        else:
            data.xfrc_applied[body_id][:] = 0

        # -----------------------------------------------------------------
        # 8.7 执行控制
        # -----------------------------------------------------------------
        data.ctrl[:] = tau_inner
        last_tau = tau_inner.copy()

        # -----------------------------------------------------------------
        # 8.8 仿真步进
        # -----------------------------------------------------------------
        mujoco.mj_step(model, data)
        steps += 1

        # -----------------------------------------------------------------
        # 8.9 同步可视化
        # -----------------------------------------------------------------
        viewer.sync()
        app.processEvents()

        # 打印信息
        if steps % 100 == 0:
            print(f"Step {steps}: "
                  f"e_q_norm={np.linalg.norm(admittance_ctrl.e_q):.4f}, "
                  f"tau_ext_norm={np.linalg.norm(tau_ext):.4f}")
```

---

## 4. 对比分析

### 4.1 控制方向对比

| 特性 | 关节空间阻抗控制 | 关节空间导纳控制 |
|------|----------------|----------------|
| **因果关系** | 位置误差 → 力矩 | 外力矩 → 位置修正 |
| **控制输入** | $e_q = q_d - q$ | $\tau_{ext}$ |
| **控制输出** | $\tau$ (关节力矩) | $q_{cmd}$ (关节位置命令) |
| **控制律** | $\tau = M(K_pe_q - K_d\dot{q}) + C + G$ | $q_{cmd} = q_{nom} + e_q$ |
| **内部状态** | 无（直接计算） | $e_q, \dot{e}_q$（积分维护） |

### 4.2 硬件需求对比

| 需求类型 | 阻抗控制 | 导纳控制 |
|---------|---------|---------|
| **执行器** | 力矩可控（直驱、SEA） | 位置伺服电机（常规工业机器人） |
| **传感器** | 关节位置编码器 | 关节位置编码器 + **力矩传感器** |
| **控制频率** | 高（500-1000 Hz） | 中（100-500 Hz） |
| **成本** | 较高（需力控执行器） | 较低（利用现有伺服驱动） |

### 4.3 性能对比

| 性能指标 | 阻抗控制 | 导纳控制 |
|---------|---------|---------|
| **位置跟踪精度** | 高 | 中（受内外环耦合影响） |
| **力控精度** | 中（间接力控） | 高（直接力反馈） |
| **柔顺性** | 被动柔顺 | 主动柔顺 |
| **稳定性** | 受环境刚度影响 | 内层稳定，外层调节 |
| **响应速度** | 快（单层控制） | 慢（双层控制） |

### 4.4 应用场景对比

| 应用场景 | 推荐方法 | 原因 |
|---------|---------|-----|
| **精密装配** | 导纳控制 | 需要精确力感知和位置调整 |
| **抛光打磨** | 阻抗控制 | 需要恒力输出，环境刚度高 |
| **人机协作** | 导纳控制 | 安全性要求高，使用现有伺服驱动 |
| **碰撞检测** | 阻抗控制 | 可无传感器实现（基于力矩反馈） |
| **柔性物体抓取** | 导纳控制 | 需要细腻的力感知 |
| **高速运动** | 阻抗控制 | 单层控制，响应快 |

---

## 5. 参数调节指南

### 5.1 刚度参数 $K_d$ 调节

**物理意义**：虚拟弹簧刚度，决定**静态柔顺度**。

$$
\boxed{\Delta q = \frac{\tau_{ext}}{K_d}} \quad \text{(准静态)}
$$

**调节原则**：

| 目标 | 刚度设置 | 典型值 | 效果 |
|------|---------|-------|------|
| **高精度定位** | 高刚度 | 100-500 N·m/rad | 位置误差小，力顺应性差 |
| **柔顺交互** | 低刚度 | 5-50 N·m/rad | 力顺应性好，位置误差大 |
| **混合任务** | 中等刚度 | 50-100 N·m/rad | 平衡精度和柔顺性 |

**调节步骤**：
1. 设置 $K_d = 0$（纯阻尼）
2. 逐步增大 $K_d$，观察位置回复力
3. 当位置误差满足要求时停止
4. 检查力顺应性是否可接受

### 5.2 阻尼参数 $D_d$ 调节

**物理意义**：虚拟阻尼器，决定**动态响应**和**稳定性**。

**调节原则**：

| 目标 | 阻尼设置 | 典型值 | 效果 |
|------|---------|-------|------|
| **快速响应** | 低阻尼 | 10-50 N·m·s/rad | 响应快，可能振荡 |
| **稳定运行** | 高阻尼 | 50-200 N·m·s/rad | 无振荡，响应慢 |
| **临界阻尼** | $D_d = 2\sqrt{K_d M_d}$ | 计算值 | 最快无超调响应 |

**调节步骤**：
1. 固定 $K_d$ 和 $M_d$
2. 从 $D_d = 0$ 开始
3. 逐步增大，观察振荡消除情况
4. 目标：刚好无振荡（临界阻尼）

**临界阻尼计算示例**：
```python
K_d = np.array([50, 50, 40, 20, 20, 10])
M_d = np.array([2.0, 2.0, 1.5, 0.5, 0.5, 0.3])
D_d_critical = 2 * np.sqrt(K_d * M_d)
print("Critical Damping:", D_d_critical)
# 输出: [20.0, 20.0, 15.49, 6.32, 6.32, 3.46]
```

### 5.3 惯量参数 $M_d$ 调节

**物理意义**：虚拟质量/惯量，决定**惯性响应**。

**调节原则**：

| 目标 | 惯量设置 | 典型值 | 效果 |
|------|---------|-------|------|
| **快速响应** | 低惯量 | 0.1-1.0 kg·m² | 加速快，易受冲击 |
| **缓冲冲击** | 高惯量 | 2.0-10.0 kg·m² | 平滑运动，响应慢 |
| **匹配真实** | 机器人惯量 | 通过URDF获取 | 自然动力学 |

**调节建议**：
- 导纳控制：从小惯量开始（0.5-2.0），根据需要增大
- 阻抗控制：通常令 $M_d = M(q)$（简化实现）

### 5.4 典型参数配置示例

#### 场景1：精密装配（导纳控制）

```python
# 低刚度，高阻尼，中等惯量
M_adm = np.array([1.0, 1.0, 0.8, 0.3, 0.3, 0.2])
D_adm = np.array([60, 60, 50, 20, 20, 10])
K_adm = np.array([30, 30, 25, 10, 10, 5])
```

**特点**：
- 柔顺度高，易于对齐
- 阻尼大，稳定性好
- 适合孔轴配合等任务

#### 场景2：抛光打磨（阻抗控制）

```python
# 高刚度，高阻尼
kj = np.array([150, 150, 120, 80, 80, 50])
dj = np.array([100, 100, 80, 50, 50, 30])
```

**特点**：
- 刚度高，保持恒力
- 阻尼大，抑制振动
- 快速响应接触变化

#### 场景3：人机协作（导纳控制）

```python
# 低刚度，低阻尼，低惯量
M_adm = np.array([0.5, 0.5, 0.3, 0.1, 0.1, 0.05])
D_adm = np.array([20, 20, 15, 8, 8, 4])
K_adm = np.array([10, 10, 8, 5, 5, 3])
```

**特点**：
- 极高柔顺性
- 快速响应人的推拉
- 安全第一

---

## 6. 完整仿真示例

### 6.1 对比实验：阻抗 vs 导纳

**实验目标**：在相同轨迹和扰动下，对比两种控制方法的性能。

**实验setup**：
- 机器人：6自由度协作机器人
- 轨迹：关节1做正弦往复运动
- 扰动：在t=5s时施加50 N·m阶跃力矩
- 指标：位置跟踪误差、力顺应性

**完整代码**：

```python
import numpy as np
import matplotlib.pyplot as plt

# =========================================================================
# 实验参数
# =========================================================================
dt = 0.001  # 1ms控制周期
T = 10.0    # 10秒仿真
N = int(T / dt)

# 关节空间参数
K = np.array([50, 50, 40, 20, 20, 10])
D = np.array([40, 40, 30, 15, 15, 8])
M = np.array([2.0, 2.0, 1.5, 0.5, 0.5, 0.3])

# 名义轨迹（关节1正弦）
def q_nominal(t):
    q = np.zeros(6)
    q[0] = 0.5 * np.sin(2 * np.pi * 0.5 * t)  # 0.5 Hz正弦
    return q

# 外部扰动
def tau_ext(t):
    tau = np.zeros(6)
    if 5.0 <= t < 7.0:
        tau[0] = 50.0  # 关节1施加50 N·m
    return tau

# =========================================================================
# 阻抗控制仿真
# =========================================================================
def simulate_impedance():
    q = np.zeros(6)
    qd = np.zeros(6)

    q_hist = np.zeros((N, 6))
    e_hist = np.zeros((N, 6))

    for i in range(N):
        t = i * dt
        q_d = q_nominal(t)
        e_q = q_d - q

        # 简化阻抗控制律（PD + 补偿）
        tau = K * e_q - D * qd  # 假设M=I, C=0, G=0
        tau += tau_ext(t)  # 外部扰动

        # 简化动力学（假设M=I）
        qdd = tau

        # 欧拉积分
        qd += qdd * dt
        q += qd * dt

        q_hist[i] = q
        e_hist[i] = e_q

    return q_hist, e_hist

# =========================================================================
# 导纳控制仿真
# =========================================================================
def simulate_admittance():
    q = np.zeros(6)
    qd = np.zeros(6)
    e = np.zeros(6)
    ed = np.zeros(6)

    q_hist = np.zeros((N, 6))
    e_hist = np.zeros((N, 6))

    M_inv = 1.0 / M

    for i in range(N):
        t = i * dt
        q_nom = q_nominal(t)
        tau_e = tau_ext(t)

        # 导纳方程
        edd = M_inv * (tau_e - D * ed - K * e)
        ed += edd * dt
        e += ed * dt

        # 输出关节命令
        q_cmd = q_nom + e

        # 内层位置控制（简化为理想跟踪）
        Kp_inner = 500.0
        Kd_inner = 50.0
        tau_inner = Kp_inner * (q_cmd - q) - Kd_inner * qd

        # 简化动力学
        qdd = tau_inner + tau_e
        qd += qdd * dt
        q += qd * dt

        q_hist[i] = q
        e_hist[i] = q_cmd - q

    return q_hist, e_hist

# =========================================================================
# 运行仿真
# =========================================================================
print("Simulating Impedance Control...")
q_imp, e_imp = simulate_impedance()

print("Simulating Admittance Control...")
q_adm, e_adm = simulate_admittance()

# =========================================================================
# 绘图对比
# =========================================================================
t_vec = np.arange(N) * dt
q_nom_vec = np.array([q_nominal(t)[0] for t in t_vec])

plt.figure(figsize=(12, 8))

# 子图1：关节1位置
plt.subplot(3, 1, 1)
plt.plot(t_vec, q_nom_vec, 'k--', label='Nominal', linewidth=2)
plt.plot(t_vec, q_imp[:, 0], 'b-', label='Impedance', alpha=0.7)
plt.plot(t_vec, q_adm[:, 0], 'r-', label='Admittance', alpha=0.7)
plt.axvline(5.0, color='gray', linestyle=':', label='Disturbance Start')
plt.axvline(7.0, color='gray', linestyle=':')
plt.ylabel('Joint 1 Position [rad]')
plt.legend()
plt.grid(True)
plt.title('Joint-Space Control Comparison')

# 子图2：位置误差
plt.subplot(3, 1, 2)
plt.plot(t_vec, e_imp[:, 0], 'b-', label='Impedance Error')
plt.plot(t_vec, e_adm[:, 0], 'r-', label='Admittance Error')
plt.axvline(5.0, color='gray', linestyle=':')
plt.axvline(7.0, color='gray', linestyle=':')
plt.ylabel('Position Error [rad]')
plt.legend()
plt.grid(True)

# 子图3：外部力矩
plt.subplot(3, 1, 3)
tau_e_vec = np.array([tau_ext(t)[0] for t in t_vec])
plt.plot(t_vec, tau_e_vec, 'g-', label='External Torque')
plt.ylabel('Torque [N·m]')
plt.xlabel('Time [s]')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.savefig('joint_control_comparison.png', dpi=150)
plt.show()

# 性能指标
print("\n" + "="*50)
print("Performance Metrics")
print("="*50)
print(f"Impedance Control:")
print(f"  Max Error: {np.max(np.abs(e_imp[:, 0])):.4f} rad")
print(f"  RMS Error: {np.sqrt(np.mean(e_imp[:, 0]**2)):.4f} rad")

print(f"\nAdmittance Control:")
print(f"  Max Error: {np.max(np.abs(e_adm[:, 0])):.4f} rad")
print(f"  RMS Error: {np.sqrt(np.mean(e_adm[:, 0]**2)):.4f} rad")
```

### 6.2 预期结果分析

**关键观察点**：

1. **扰动前（t < 5s）**：
   - 阻抗控制：误差小，跟踪精确
   - 导纳控制：误差略大（双层控制延迟）

2. **扰动期间（5s ≤ t < 7s）**：
   - 阻抗控制：位置明显偏离（被动柔顺）
   - 导纳控制：位置主动调整，力被吸收

3. **扰动后（t ≥ 7s）**：
   - 阻抗控制：快速恢复
   - 导纳控制：逐渐恢复（受惯量和阻尼影响）

**结论**：
- 阻抗控制适合精确位置控制 + 被动柔顺
- 导纳控制适合主动力感知 + 安全交互

---

## 7. 总结

### 7.1 核心要点回顾

| 方面 | 关节空间阻抗控制 | 关节空间导纳控制 |
|------|----------------|----------------|
| **控制方程** | $\tau = M(K_pe_q - K_d\dot{q}) + C + G$ | $M_d\ddot{e}_q + D_d\dot{e}_q + K_de_q = \tau_{ext}$ |
| **输入** | 目标关节位置 $q_d$ | 外部力矩 $\tau_{ext}$ |
| **输出** | 关节力矩 $\tau$ | 关节位置命令 $q_{cmd}$ |
| **控制层级** | 单层（直接力矩） | 双层（外层柔顺+内层位置） |
| **关键优势** | 高精度、快速响应 | 高柔顺性、主动力感知 |
| **硬件需求** | 力矩可控执行器 | 力/力矩传感器 |
| **典型应用** | 高速轨迹跟踪 | 精密装配、人机协作 |

### 7.2 实现关键技术

1. **逆运动学求解**（阻抗控制）
   - 算法：阻尼最小二乘（Damped Least Squares）
   - 关键：使用当前关节作为初值，确保连续性
   - 失败处理：保持上次力矩，避免突变

2. **动力学计算**（两者通用）
   - 惯量矩阵：CRBA算法
   - 科氏力：递归牛顿欧拉算法
   - 重力补偿：逆动力学

3. **外力估计**（导纳控制）
   - 基于模型：$\tau_{ext} = M\ddot{q} + C\dot{q} + G - \tau_{cmd}$
   - 关键：低通滤波减少噪声
   - 替代方案：力矩传感器直接测量

4. **数值积分**（导纳控制）
   - 基础：欧拉法（简单、实时性好）
   - 改进：龙格库塔（精度高、稳定性好）
   - 关键：防止积分漂移

### 7.3 参数调节流程

**阻抗控制调参**：
```
1. 设置初始值: Kp=50, Kd=80
2. 测试位置跟踪性能
3. 调节Kp: 增大→更硬, 减小→更软
4. 调节Kd: 增大→更稳定, 减小→更快
5. 施加外力测试柔顺性
6. 迭代优化直到满意
```

**导纳控制调参**：
```
1. 设置初始值: K=30, D=40, M=1.0
2. 施加恒定外力测试静态柔顺度
3. 调节K: e_static = τ_ext / K
4. 施加阶跃外力测试动态响应
5. 调节D: 临界阻尼 D = 2√(KM)
6. 调节M: 响应速度 vs 平滑度
7. 迭代优化
```

### 7.4 常见问题与解决

| 问题 | 可能原因 | 解决方案 |
|------|---------|---------|
| **振荡** | 阻尼不足 | 增大 $K_d$ 或 $D_d$ |
| **跟踪慢** | 增益过低 | 增大 $K_p$ 或减小 $M_d$ |
| **力顺应性差** | 刚度过高 | 减小 $K_d$ |
| **IK失败** | 目标超出工作空间 | 检查目标位姿可达性 |
| **积分漂移** | 数值误差累积 | 添加积分限幅或重置机制 |
| **噪声大** | 速度估计不准 | 低通滤波或状态观测器 |

### 7.5 推荐学习路径

1. **理论学习**：
   - 机器人动力学（Craig, Siciliano教材）
   - 控制理论（PID、状态空间）
   - Pinocchio库文档

2. **代码实践**：
   - 从简化PD控制开始
   - 逐步添加动力学补偿
   - 实现完整阻抗/导纳控制

3. **仿真验证**：
   - MuJoCo基础教程
   - 单关节→多关节
   - 静态→动态→接触

4. **实机部署**：
   - 硬件接口适配
   - 实时性优化
   - 安全性验证

---

## 参考文献

1. **机器人动力学与控制**
   - Siciliano, B., et al. *Robotics: Modelling, Planning and Control*. Springer, 2009.
   - Craig, J. J. *Introduction to Robotics: Mechanics and Control*. Pearson, 2017.

2. **阻抗/导纳控制理论**
   - Hogan, N. "Impedance Control: An Approach to Manipulation." *Journal of Dynamic Systems, Measurement, and Control*, 1985.
   - Anderson, R. J., and M. W. Spong. "Hybrid Impedance Control of Robotic Manipulators." *IEEE Journal on Robotics and Automation*, 1988.

3. **软件库文档**
   - Pinocchio: https://github.com/stack-of-tasks/pinocchio
   - MuJoCo: https://mujoco.readthedocs.io
   - NumPy: https://numpy.org/doc

4. **开源实现参考**
   - DUCO机器人控制框架
   - Franka Emika libfranka
   - ROS Control

---

**文档版本**：v1.0
**最后更新**：2026-02-08
**作者**：基于joint_impedance_control_byduco项目实现
**许可证**：MIT License
