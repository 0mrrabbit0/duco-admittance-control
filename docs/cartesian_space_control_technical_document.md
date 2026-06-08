# 笛卡尔空间阻抗控制与导纳控制技术文档

## 目录

1. [引言](#1-引言)
2. [笛卡尔空间阻抗控制](#2-笛卡尔空间阻抗控制)
   - 2.1 [理论基础与公式推导](#21-理论基础与公式推导)
   - 2.2 [控制律设计](#22-控制律设计)
   - 2.3 [算法伪代码](#23-算法伪代码)
   - 2.4 [MuJoCo仿真实现](#24-mujoco仿真实现)
3. [笛卡尔空间导纳控制](#3-笛卡尔空间导纳控制)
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

笛卡尔空间控制（也称任务空间控制）是机器人控制中最直观、最常用的方法之一。相比于关节空间控制，笛卡尔空间控制具有以下特点：

- **任务描述直观**：直接在末端执行器位姿空间定义目标
- **力控更自然**：接触力在笛卡尔空间定义（如恒力打磨）
- **轨迹规划简单**：直线、圆弧等轨迹在笛卡尔空间容易描述
- **人机交互友好**：符合人的直觉认知

本文档详细介绍笛卡尔空间的**阻抗控制**和**导纳控制**两种方法，从理论推导到实际代码实现。

### 1.1 笛卡尔空间与关节空间的关系

**坐标系定义**：
- **关节空间**：$q \in \mathbb{R}^n$（n个关节角度）
- **笛卡尔空间**：$x = [p^T, \phi^T]^T \in \mathbb{R}^6$
  - $p \in \mathbb{R}^3$：位置 $[x, y, z]^T$
  - $\phi \in \mathbb{R}^3$：姿态（旋转向量、欧拉角等）

**运动学映射**：

$$
\boxed{\dot{x} = J(q)\dot{q}}
$$

其中 $J(q) \in \mathbb{R}^{6 \times n}$ 是雅可比矩阵。

**力矩映射**：

$$
\boxed{\tau = J^T(q) F_{cart}}
$$

其中 $F_{cart} \in \mathbb{R}^6$ 是笛卡尔空间的力/力矩向量。

---

## 2. 笛卡尔空间阻抗控制

### 2.1 理论基础与公式推导

#### 2.1.1 笛卡尔空间动力学

将关节空间动力学方程变换到笛卡尔空间：

**关节空间动力学**：
$$
M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau + J^T F_{ext}
$$

**笛卡尔空间动力学**：
$$
\boxed{\Lambda(q)\ddot{x} + \mu(q, \dot{q})\dot{x} + \eta(q) = F + F_{ext}}
$$

其中：
- $\Lambda(q) = (JM^{-1}J^T)^{-1}$：笛卡尔空间惯量矩阵
- $\mu(q, \dot{q}) = \Lambda J M^{-1} C - \Lambda \dot{J}$：笛卡尔科里奥利矩阵
- $\eta(q) = \Lambda J M^{-1} G$：笛卡尔重力项
- $F = (J^T)^{-1} \tau$：等效笛卡尔力

#### 2.1.2 目标阻抗模型

笛卡尔空间阻抗控制的目标是让末端执行器表现出虚拟的质量-弹簧-阻尼系统：

$$
\boxed{M_d \ddot{e}_x + D_d \dot{e}_x + K_d e_x = F_{ext}}
$$

其中：
- $e_x = x_d - x$：笛卡尔位姿误差（6维向量）
  - $e_p = p_d - p$：位置误差（3维）
  - $e_o = \text{Log}(R_d R^T)$：姿态误差（旋转向量，3维）
- $\dot{e}_x$：笛卡尔速度误差
- $M_d \in \mathbb{R}^{6 \times 6}$：期望虚拟惯量矩阵
- $D_d \in \mathbb{R}^{6 \times 6}$：期望虚拟阻尼矩阵
- $K_d \in \mathbb{R}^{6 \times 6}$：期望虚拟刚度矩阵

#### 2.1.3 姿态误差计算

笛卡尔空间阻抗控制的一个关键问题是**姿态误差的计算**。

**位置误差**（简单）：
$$
e_p = p_d - p
$$

**姿态误差**（复杂）：

**方法1：旋转矩阵误差**
$$
R_{err} = R_d R^T
$$

然后转换为旋转向量（轴角表示）：
$$
\boxed{e_o = \text{Log}(R_{err})} \quad \text{(Pinocchio: pin.log3)}
$$

**方法2：四元数误差**（可选）
$$
q_{err} = q_d \otimes q^{-1}
$$

$$
e_o = 2 \cdot \text{sign}(q_{err,w}) \cdot [q_{err,x}, q_{err,y}, q_{err,z}]^T
$$

**组合误差向量**：
$$
e_x = \begin{bmatrix} e_p \\ e_o \end{bmatrix} \in \mathbb{R}^6
$$

#### 2.1.4 简化控制律推导

**完整形式（理论推导）**：

从笛卡尔动力学方程和目标阻抗模型，可推导出：

$$
F = \Lambda(q)\ddot{x}_d + \mu(q, \dot{q})\dot{x} + \eta(q) + M_d^{-1}(D_d\dot{e}_x + K_d e_x)
$$

$$
\tau = J^T F + C(q, \dot{q})\dot{q} + G(q)
$$

**简化形式（工程实现）**：

在实际应用中，通常省略笛卡尔惯量项，采用简化的PD控制律：

$$
\boxed{F_{cart} = K_d \cdot e_x - D_d \cdot \dot{x}}
$$

$$
\boxed{\tau = J^T(q) F_{cart} + C(q, \dot{q})\dot{q} + G(q)}
$$

**关键简化**：
- 省略 $\Lambda(q)$ 的计算（避免求 $M^{-1}$）
- 虚拟惯量由机器人真实惯量决定
- 计算效率高，实时性好

### 2.2 控制律设计

#### 2.2.1 笛卡尔阻抗控制完整流程

```
输入: x_d, R_d (期望位置和姿态)
      K_d, D_d (刚度和阻尼矩阵)

步骤:
1. 正向运动学: (x, R) = FK(q)
2. 计算位置误差: e_p = p_d - p
3. 计算姿态误差: e_o = Log(R_d * R^T)
4. 组合误差: e_x = [e_p; e_o]
5. 计算雅可比: J = Jacobian(q)
6. 计算笛卡尔速度: ẋ = J * q̇
7. 阻抗控制律: F_cart = K_d * e_x - D_d * ẋ
8. 力矩映射: τ = J^T * F_cart
9. 动力学补偿: τ += C(q,q̇) + G(q)

输出: τ (关节力矩)
```

#### 2.2.2 参数矩阵设计

**对角矩阵形式**（最常用）：

$$
K_d = \text{diag}([k_x, k_y, k_z, k_{rx}, k_{ry}, k_{rz}])
$$

$$
D_d = \text{diag}([d_x, d_y, d_z, d_{rx}, d_{ry}, d_{rz}])
$$

**典型参数值**（单位：N/m, N·m/rad）：

| 参数 | 位置刚度 | 姿态刚度 | 位置阻尼 | 姿态阻尼 |
|------|---------|---------|---------|---------|
| **精密操作** | 300-1000 | 50-200 | 100-300 | 20-80 |
| **柔顺交互** | 50-200 | 10-50 | 30-100 | 5-20 |
| **恒力控制** | 500-2000 | 100-500 | 200-500 | 50-150 |

**各向异性刚度**（示例）：
```python
# Z方向（垂直）柔顺，XY方向（水平）刚硬
K_d = np.array([300, 300, 100, 50, 50, 50])
D_d = np.array([120, 120, 40, 20, 20, 20])
```

### 2.3 算法伪代码

#### 2.3.1 完整版（简化实现）

```
Algorithm: Cartesian-Space Impedance Control
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_d, R_d          // 期望位置 (3,) 和姿态 (3×3)
        K_d, D_d          // 刚度、阻尼 (6,) 对角向量
        Δt                // 控制周期
Output: τ                 // 关节力矩 (n,)

State:  q_prev            // 上一周期关节位置
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  q_prev ← GetJointPosition()
2:
// 控制循环（每个周期执行）
3:  loop forever:
4:      // ═══════════════════════════════════════════════════
5:      // Step 1: 获取当前状态
6:      // ═══════════════════════════════════════════════════
7:      q ← GetJointPosition()              // 关节位置 (n,)
8:      q̇ ← (q - q_prev) / Δt               // 关节速度估计
9:      q_prev ← q
10:
11:     // ═══════════════════════════════════════════════════
12:     // Step 2: 正向运动学
13:     // ═══════════════════════════════════════════════════
14:     (x, R) ← ForwardKinematics(q)       // 当前位置和姿态
15:
16:     // ═══════════════════════════════════════════════════
17:     // Step 3: 计算笛卡尔误差
18:     // ═══════════════════════════════════════════════════
19:     // 位置误差
20:     e_p ← x_d - x                       // (3,)
21:
22:     // 姿态误差（旋转向量表示）
23:     R_err ← R_d · R^T                   // 误差旋转矩阵
24:     e_o ← Log(R_err)                    // 转换为旋转向量 (3,)
25:
26:     // 组合6D误差向量
27:     e_cart ← [e_p; e_o]                 // (6,)
28:
29:     // ═══════════════════════════════════════════════════
30:     // Step 4: 计算雅可比矩阵
31:     // ═══════════════════════════════════════════════════
32:     J ← Jacobian(q)                     // (6×n)
33:
34:     // ═══════════════════════════════════════════════════
35:     // Step 5: 计算笛卡尔速度
36:     // ═══════════════════════════════════════════════════
37:     ẋ ← J · q̇                            // (6,)
38:
39:     // ═══════════════════════════════════════════════════
40:     // Step 6: 阻抗控制律（简化PD控制）
41:     // ═══════════════════════════════════════════════════
42:     // F_cart = K_d ⊙ e_cart - D_d ⊙ ẋ
43:     F_cart ← K_d ⊙ e_cart - D_d ⊙ ẋ     // ⊙ 逐元素乘法 (6,)
44:
45:     // ═══════════════════════════════════════════════════
46:     // Step 7: 力矩映射（雅可比转置）
47:     // ═══════════════════════════════════════════════════
48:     τ ← J^T · F_cart                    // (n,)
49:
50:     // ═══════════════════════════════════════════════════
51:     // Step 8: 动力学补偿
52:     // ═══════════════════════════════════════════════════
53:     τ ← τ + Coriolis(q, q̇) + Gravity(q)
54:
55:     // ═══════════════════════════════════════════════════
56:     // Step 9: 发送力矩命令
57:     // ═══════════════════════════════════════════════════
58:     SendTorqueCommand(τ)
59:     Wait(Δt)
60: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**关键说明**：

- **第8行**：关节速度估计
  - MuJoCo仿真可直接获取 `data.qvel`
  - 实际机器人需要差分估计，建议低通滤波

- **第14行**：正向运动学
  - 使用 Pinocchio: `pin.forwardKinematics()`
  - 返回末端位置和旋转矩阵

- **第23-24行**：姿态误差计算
  - **关键步骤**：$R_{err} = R_d \cdot R^T$（世界坐标系）
  - 使用 Pinocchio: `pin.log3(R_err)` 转换为旋转向量
  - 其他库：`scipy.spatial.transform.Rotation.as_rotvec()`

- **第37行**：笛卡尔速度
  - **不是直接测量**，而是通过雅可比映射得到
  - $\dot{x} = J(q) \dot{q}$

- **第43行**：对角矩阵逐元素乘法
  - 等价于：`F_cart[i] = K_d[i] * e_cart[i] - D_d[i] * ẋ[i]`
  - 比完整矩阵乘法高效

- **第48行**：雅可比转置映射
  - **虚拟功原理**：$F_{cart} \cdot \delta x = \tau \cdot \delta q$
  - $\tau = J^T F_{cart}$ 确保能量守恒

### 2.4 MuJoCo仿真实现

#### 2.4.1 核心控制函数实现

**文件**：`cartesian_impedance_control_byduco/cartesian_ipd.py`

```python
import numpy as np
import pinocchio as pin
import utils

def torque_cartesian(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    笛卡尔空间阻抗控制力矩计算

    数学原理:
    --------
    控制律: F = K * (x_d - x) - D * ẋ
           τ = J^T * F + C(q,q̇) + G(q)

    参数:
    ----
    robot : Robot实例
        包含运动学、动力学计算接口
    sim : MuJoCo仿真对象
        提供关节位置和速度
    k : np.array (6,)
        笛卡尔刚度 [kx, ky, kz, krx, kry, krz]
    d : np.array (6,)
        笛卡尔阻尼 [dx, dy, dz, drx, dry, drz]
    desired_pos : np.array (3,)
        期望末端位置
    desired_ori : np.array (3,3)
        期望末端姿态（旋转矩阵）
    tau_last : np.array (n,)
        上一步力矩（输入验证失败时返回）

    返回:
    ----
    tau : np.array (n,)
        关节控制力矩
    ok : bool
        是否成功计算
    """
    # =========================================================================
    # Step 1: 获取当前关节状态
    # =========================================================================
    if hasattr(sim, 'data'):
        q = np.array(sim.data.qpos[:])   # 关节位置
        qd = np.array(sim.data.qvel[:])  # 关节速度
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
        return tau_last, False

    # =========================================================================
    # Step 3: 获取雅可比矩阵
    # =========================================================================
    # robot.jacobian() 返回 6×n 的雅可比矩阵
    # 参考坐标系: LOCAL_WORLD_ALIGNED (末端局部坐标系，但对齐世界坐标系)
    J = np.array(robot.jacobian())  # (6, n)

    # =========================================================================
    # Step 4: 正向运动学 - 获取当前末端位姿
    # =========================================================================
    # robot.fk() 返回 (rotation_matrix, position)
    current_rot_list, current_pos_list = robot.fk()
    current_rot = np.array(current_rot_list)  # (3, 3)
    current_pos = np.array(current_pos_list)  # (3,)

    # =========================================================================
    # Step 5: 计算笛卡尔空间误差
    # =========================================================================

    # 5.1 位置误差
    pos_err = desired_pos.flatten() - current_pos  # (3,)

    # 5.2 姿态误差
    # 计算误差旋转矩阵: R_err = R_d * R_c^T
    # 物理意义: 从当前姿态到期望姿态需要的旋转
    R_err = desired_ori @ current_rot.T  # (3, 3)

    # 转换为旋转向量表示（轴角）
    # pin.log3() 实现了 SO(3) 流形上的对数映射
    # 返回: 旋转向量 ω，满足 R_err = exp(ω̂)
    ori_err = pin.log3(R_err)  # (3,)

    # 5.3 组合6D误差向量
    err_cart = np.concatenate([pos_err, ori_err])  # (6,)

    # =========================================================================
    # Step 6: 计算笛卡尔速度
    # =========================================================================
    # 通过雅可比映射: ẋ = J(q) * q̇
    # 注意: 笛卡尔速度不能直接测量，必须通过关节速度计算
    v_cart = J @ qd  # (6,)

    # =========================================================================
    # Step 7: 阻抗控制律
    # =========================================================================
    # 简化形式: F = K * e - D * v
    # 使用 np.multiply() 实现对角矩阵的逐元素乘法
    # 等价于: F[i] = k[i] * err_cart[i] - d[i] * v_cart[i]
    F_cart = np.multiply(k, err_cart) - np.multiply(d, v_cart)  # (6,)

    # =========================================================================
    # Step 8: 力矩映射（雅可比转置）
    # =========================================================================
    # 虚拟功原理: δW = F^T δx = τ^T δq
    # 由于 δx = J δq，得到 τ = J^T F
    tau = J.T @ F_cart  # (n,)

    # =========================================================================
    # Step 9: 动力学补偿
    # =========================================================================
    # 添加重力补偿和科氏力/离心力补偿
    # 这样可以将机器人的真实动力学"抵消"，只留下虚拟阻抗
    tau += robot.gravity_torque()  # 重力补偿
    tau += robot.coriolis()         # 科氏力和离心力补偿

    return tau, True
```

**代码详解**：

| 代码行 | 数学对应 | 说明 |
|--------|---------|------|
| `pos_err = desired_pos - current_pos` | $e_p = p_d - p$ | 位置误差（3D向量） |
| `R_err = desired_ori @ current_rot.T` | $R_{err} = R_d R^T$ | 误差旋转矩阵 |
| `ori_err = pin.log3(R_err)` | $e_o = \text{Log}(R_{err})$ | 旋转向量形式 |
| `v_cart = J @ qd` | $\dot{x} = J\dot{q}$ | 笛卡尔速度映射 |
| `F_cart = k * err_cart - d * v_cart` | $F = K_d e - D_d \dot{x}$ | 阻抗控制律 |
| `tau = J.T @ F_cart` | $\tau = J^T F$ | 力矩映射 |
| `tau += gravity + coriolis` | $\tau_{total} = J^TF + C + G$ | 动力学补偿 |

#### 2.4.2 完整仿真主循环

**文件**：`cartesian_impedance_control_byduco/main.py`

```python
import mujoco
import mujoco.viewer
from cartesian_ipd import torque_cartesian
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
    # 4. 笛卡尔阻抗控制参数设置
    # ---------------------------------------------------------------------
    # 目标位姿（初始设为当前位姿）
    desired_pos = pos_init.copy()
    desired_ori = ori_init.copy()

    # 笛卡尔空间刚度和阻尼
    # 格式: [x, y, z, rx, ry, rz]
    # 单位: N/m (位置), N·m/rad (姿态)
    kc = np.array([200, 200, 200, 20, 20, 20], dtype=np.float32)  # 刚度
    dc = np.array([80, 30, 30, 8, 8, 8], dtype=np.float32)        # 阻尼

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
        title="Cartesian Impedance Control - End Effector Position"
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
        # 周期: 180步 = 0.36秒 (假设dt=2ms)
        angle = steps / 180 * np.pi
        desired_pos[0] = pos_init[0] + 0.1 * math.cos(angle)
        desired_pos[1] = pos_init[1] + 0.1 * math.sin(angle)

        # -----------------------------------------------------------------
        # 7.2 计算笛卡尔阻抗控制力矩
        # -----------------------------------------------------------------
        tau, ok = torque_cartesian(
            Robot, data,
            kc, dc,
            desired_pos, desired_ori,
            last_tau
        )

        # -----------------------------------------------------------------
        # 7.3 施加外部扰动力（测试阻抗特性）
        # -----------------------------------------------------------------
        # 在1000-1100步之间施加50N的X方向力
        if 1000 <= steps < 1100:
            data.xfrc_applied[body_id][0] = 50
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

**关键数据流**：

```
MuJoCo仿真
    │
    ├─> data.qpos (关节位置) ─┐
    └─> data.qvel (关节速度) ─┤
                              │
                              ▼
                        Robot.fk() ──> (x, R)
                              │
                              ▼
                        e_x = [x_d - x; Log(R_d*R^T)]
                              │
                              ▼
                        ẋ = J(q) @ q̇
                              │
                              ▼
                        F_cart = K·e_x - D·ẋ
                              │
                              ▼
                        τ = J^T·F_cart + C + G
                              │
                              ▼
                        data.ctrl[:] = τ
                              │
                              ▼
                        mujoco.mj_step()
```

---

## 3. 笛卡尔空间导纳控制

### 3.1 理论基础与公式推导

#### 3.1.1 导纳控制核心思想

笛卡尔空间导纳控制的目标是：**根据外力修正笛卡尔轨迹**。

**控制方向**：
- 阻抗控制：位置误差 → 力
- 导纳控制：外力 → 位置修正

**笛卡尔导纳方程**：

$$
\boxed{M_d \ddot{e}_x + D_d \dot{e}_x + K_d e_x = F_{ext}}
$$

其中：
- $e_x \in \mathbb{R}^6$：笛卡尔柔性偏移量
- $\dot{e}_x \in \mathbb{R}^6$：笛卡尔速度偏移
- $F_{ext} \in \mathbb{R}^6$：外部力/力矩 $[F_x, F_y, F_z, \tau_x, \tau_y, \tau_z]^T$

#### 3.1.2 控制架构

**双层控制结构**：

```
外层: 笛卡尔导纳控制器
    F_ext ──> [导纳模型] ──> e_x ──> x_cmd = x_nominal + e_x

内层: 笛卡尔阻抗控制器（或关节位置控制器）
    x_cmd ──> [阻抗控制/IK+PD] ──> τ ──> 机器人
```

**关键特点**：
- 外层在笛卡尔空间运行
- 内层可以是笛卡尔阻抗控制或关节位置控制
- 需要力传感器测量 $F_{ext}$

#### 3.1.3 离散时间实现

**求解方向**：从外力计算加速度，通过积分得到位置修正。

**Step 1**：计算加速度（导纳方程）

$$
\ddot{e}_x = M_d^{-1}(F_{ext} - D_d \dot{e}_x - K_d e_x)
$$

**Step 2**：欧拉积分（速度）

$$
\dot{e}_x[k] = \dot{e}_x[k-1] + \ddot{e}_x[k] \cdot \Delta t
$$

**Step 3**：欧拉积分（位置）

$$
e_x[k] = e_x[k-1] + \dot{e}_x[k] \cdot \Delta t
$$

**Step 4**：计算输出笛卡尔命令

位置修正：
$$
p_{cmd} = p_{nominal} + e_x[0:2]
$$

姿态修正（使用指数映射）：
$$
R_{cmd} = \text{Exp}(e_x[3:5]) \cdot R_{nominal}
$$

#### 3.1.4 姿态积分问题

笛卡尔导纳控制的难点在于**姿态的积分**。

**位置部分**（简单）：
$$
p_{cmd} = p_{nominal} + \Delta p
$$

**姿态部分**（复杂）：

**方法1：小角度近似**（仅适用于小偏差）
$$
R_{cmd} \approx R_{nominal} (I + [\omega]_\times)
$$

其中 $[\omega]_\times$ 是反对称矩阵。

**方法2：指数映射**（通用方法）
$$
\boxed{R_{cmd} = \text{Exp}(\omega) \cdot R_{nominal}}
$$

其中 $\omega = e_o$ 是旋转向量偏移。

使用 Pinocchio:
```python
R_offset = pin.exp3(e_o)  # 旋转向量 → 旋转矩阵
R_cmd = R_offset @ R_nominal
```

### 3.2 控制律设计

#### 3.2.1 完整版（M-D-K三参数）

**状态空间形式**：

$$
\begin{bmatrix} \dot{e}_x \\ \ddot{e}_x \end{bmatrix} =
\begin{bmatrix} 0 & I \\ -M_d^{-1}K_d & -M_d^{-1}D_d \end{bmatrix}
\begin{bmatrix} e_x \\ \dot{e}_x \end{bmatrix} +
\begin{bmatrix} 0 \\ M_d^{-1} \end{bmatrix} F_{ext}
$$

**系统特性**：
- 二阶系统，具有超调和振荡
- 虚拟质量 $M_d$ 影响响应速度
- 阻尼 $D_d$ 控制超调量
- 刚度 $K_d$ 决定静态柔顺度

#### 3.2.2 简化版（D-K两参数）

省略虚拟惯量，退化为一阶系统：

$$
D_d \dot{e}_x + K_d e_x = F_{ext}
$$

直接求解速度：

$$
\dot{e}_x = D_d^{-1}(F_{ext} - K_d e_x)
$$

位置积分：

$$
e_x[k] = e_x[k-1] + \dot{e}_x[k] \cdot \Delta t
$$

**优势**：
- 计算简单（少一次积分）
- 无超调（一阶系统）
- 稳定性好
- **最常用**于工程实践

#### 3.2.3 外力测量方法

**方法1：力/力矩传感器**（直接测量）

$$
F_{ext} = F_{sensor}
$$

通常安装在末端执行器处，直接测量笛卡尔空间的力和力矩。

**方法2：基于关节力矩估计**

$$
\tau_{ext} = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) - \tau_{cmd}
$$

$$
F_{ext} = (J^T)^{-1} \tau_{ext}
$$

**注意**：雅可比逆可能奇异，实际使用伪逆：
$$
F_{ext} = (J^T)^\dagger \tau_{ext} = J (JJ^T)^{-1} \tau_{ext}
$$

### 3.3 算法伪代码

#### 3.3.1 完整版（M-D-K三参数）

```
Algorithm: Cartesian-Space Admittance Control (Full MDK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_nominal, R_nominal  // 名义轨迹位置和姿态
        M_d, D_d, K_d         // 虚拟惯量、阻尼、刚度 (6×6)
        F_ext                 // 外部力/力矩 (6,)
        Δt                    // 控制周期
Output: x_cmd, R_cmd          // 柔顺修正后的位姿命令

State:  e, ė                  // 柔性偏移及其速度 (6,)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  M_inv ← Inverse(M_d)
2:  e ← [0, 0, 0, 0, 0, 0]^T           // 位置和姿态偏移
3:  ė ← [0, 0, 0, 0, 0, 0]^T           // 速度偏移
4:
// 控制循环（每个周期执行）
5:  loop forever:
6:      // ═══════════════════════════════════════════════════
7:      // Step 1: 读取外部力/力矩
8:      // ═══════════════════════════════════════════════════
9:      F_ext ← ReadForceSensor()      // [Fx, Fy, Fz, τx, τy, τz]^T
10:
11:     // ═══════════════════════════════════════════════════
12:     // Step 2: 计算虚拟力
13:     // ═══════════════════════════════════════════════════
14:     F_damping ← D_d ⊙ ė             // 阻尼力
15:     F_stiffness ← K_d ⊙ e           // 弹簧力
16:
17:     // ═══════════════════════════════════════════════════
18:     // Step 3: 计算加速度（导纳方程）
19:     // ═══════════════════════════════════════════════════
20:     // M_d · ë = F_ext - D_d · ė - K_d · e
21:     ë ← M_inv ⊙ (F_ext - F_damping - F_stiffness)
22:
23:     // ═══════════════════════════════════════════════════
24:     // Step 4: 欧拉积分 - 速度
25:     // ═══════════════════════════════════════════════════
26:     ė ← ė + ë · Δt
27:
28:     // ═══════════════════════════════════════════════════
29:     // Step 5: 欧拉积分 - 位置
30:     // ═══════════════════════════════════════════════════
31:     e ← e + ė · Δt
32:
33:     // ═══════════════════════════════════════════════════
34:     // Step 6: 计算输出笛卡尔命令
35:     // ═══════════════════════════════════════════════════
36:
37:     // 6.1 位置修正（直接叠加）
38:     x_cmd ← x_nominal + e[0:2]      // (3,)
39:
40:     // 6.2 姿态修正（指数映射）
41:     R_offset ← Exp(e[3:5])          // 旋转向量 → 旋转矩阵
42:     R_cmd ← R_offset · R_nominal    // 姿态修正
43:
44:     // ═══════════════════════════════════════════════════
45:     // Step 7: 输出柔顺位姿命令
46:     // ═══════════════════════════════════════════════════
47:     SendPoseCommand(x_cmd, R_cmd)
48:
49:     Wait(Δt)
50: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**关键说明**：

- **第9行**：外力测量
  - **理想情况**：6轴力/力矩传感器
  - **实际情况**：可能只有3轴力传感器，需要估计力矩
  - **无传感器**：通过关节力矩估计

- **第14-15行**：虚拟力计算
  - 阻尼力：与速度成正比，耗散能量
  - 弹簧力：与位置成正比，存储势能

- **第21行**：加速度计算
  - 对角矩阵：`ë[i] = (F_ext[i] - F_d[i] - F_k[i]) / M_d[i]`
  - 完整矩阵：需要矩阵求解

- **第26-31行**：二重积分
  - **关键**：速度和位置都是**内部状态**
  - 不需要外部测量速度
  - 积分平滑了噪声

- **第41-42行**：姿态修正
  - **关键问题**：姿态不能简单相加
  - 使用**指数映射**：$R_{offset} = \exp([\omega]_\times)$
  - Pinocchio: `pin.exp3(omega)`
  - 最终姿态：左乘或右乘（取决于参考坐标系）

#### 3.3.2 简化版（D-K两参数）

```
Algorithm: Cartesian-Space Admittance Control (Simplified DK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_nominal, R_nominal  // 名义轨迹位置和姿态
        D_d, K_d              // 虚拟阻尼、刚度 (6,)
        F_ext                 // 外部力/力矩 (6,)
        Δt                    // 控制周期
Output: x_cmd, R_cmd          // 柔顺修正后的位姿命令

State:  e, ė                  // 柔性偏移及其速度 (6,)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  e ← [0, 0, 0, 0, 0, 0]^T
2:  ė ← [0, 0, 0, 0, 0, 0]^T
3:
// 控制循环（每个周期执行）
4:  loop forever:
5:      // Step 1: 读取外部力/力矩
6:      F_ext ← ReadForceSensor()
7:
8:      // Step 2: 直接计算速度（一阶系统）
9:      // D_d · ė + K_d · e = F_ext
10:     // ė = (F_ext - K_d · e) / D_d
11:     for i = 1 to 6:
12:         ė[i] ← (F_ext[i] - K_d[i] * e[i]) / D_d[i]
13:     end for
14:
15:     // Step 3: 位置积分
16:     e ← e + ė · Δt
17:
18:     // Step 4: 计算输出笛卡尔命令
19:     // 位置
20:     x_cmd ← x_nominal + e[0:2]
21:     // 姿态
22:     R_offset ← Exp(e[3:5])
23:     R_cmd ← R_offset · R_nominal
24:
25:     // Step 5: 输出命令
26:     SendPoseCommand(x_cmd, R_cmd)
27:
28:     Wait(Δt)
29: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

### 3.4 MuJoCo仿真实现

#### 3.4.1 导纳控制器类实现

**文件**：`cartesian_admittance_control_byduco/admittance_controller.py`

```python
import numpy as np

class AdmittanceController:
    """
    笛卡尔空间导纳控制器

    数学模型:
    --------
    完整版: M * ë + D * ė + K * e = F_ext
    简化版: D * ė + K * e = F_ext

    其中 e 是笛卡尔空间的"柔性偏移量" (Compliance Error)

    输出:
    ----
    Pos_cmd = Pos_nominal + e_pos
    Ori_cmd = Exp(e_rot) * Ori_nominal
    """

    def __init__(self, M, D, K, dt, initial_pos, initial_ori):
        """
        初始化导纳控制器

        参数:
        ----
        M : np.array (6,) or (6,6)
            虚拟惯量矩阵
        D : np.array (6,) or (6,6)
            虚拟阻尼矩阵
        K : np.array (6,) or (6,6)
            虚拟刚度矩阵
        dt : float
            控制周期
        initial_pos : np.array (3,)
            初始位置（用于初始化参考位姿）
        initial_ori : np.array (3,3)
            初始姿态（旋转矩阵）
        """
        # ═════════════════════════════════════════════════════════════
        # 参数处理：确保是矩阵形式
        # ═════════════════════════════════════════════════════════════
        self.M = np.diag(M) if M.ndim == 1 else M  # (6, 6)
        self.D = np.diag(D) if D.ndim == 1 else D  # (6, 6)
        self.K = np.diag(K) if K.ndim == 1 else K  # (6, 6)
        self.dt = dt

        # 预计算惯量矩阵的逆（提高实时性）
        self.M_inv = np.linalg.inv(self.M)

        # ═════════════════════════════════════════════════════════════
        # 内部状态：偏移量及其导数
        # ═════════════════════════════════════════════════════════════
        # e[0:3]: 位置偏移 [Δx, Δy, Δz]
        # e[3:6]: 姿态偏移（旋转向量） [ωx, ωy, ωz]
        self.e = np.zeros(6)
        self.de = np.zeros(6)  # 速度偏移

        # ═════════════════════════════════════════════════════════════
        # 参考位姿（用于姿态积分）
        # ═════════════════════════════════════════════════════════════
        self.ref_pos = np.array(initial_pos)
        self.ref_ori = np.array(initial_ori)  # (3, 3)

    def update(self, target_pos, target_ori, F_ext):
        """
        导纳控制更新

        参数:
        ----
        target_pos : np.array (3,)
            名义目标位置（equilibrium point）
        target_ori : np.array (3,3)
            名义目标姿态
        F_ext : np.array (6,)
            外部力/力矩 [Fx, Fy, Fz, τx, τy, τz]

        返回:
        ----
        compliant_pos : np.array (3,)
            柔顺修正后的位置命令
        compliant_ori : np.array (3,3)
            柔顺修正后的姿态命令
        compliant_vel : np.array (6,)
            柔顺速度（内部状态）
        compliant_acc : np.array (6,)
            柔顺加速度（内部状态）
        """
        # ═════════════════════════════════════════════════════════════
        # Step 1: 计算虚拟力
        # ═════════════════════════════════════════════════════════════
        # 导纳方程: M * ë + D * ė + K * e = F_ext

        damping_force = self.D @ self.de      # D * ė (6,)
        stiffness_force = self.K @ self.e     # K * e (6,)

        # ═════════════════════════════════════════════════════════════
        # Step 2: 计算加速度（导纳方程）
        # ═════════════════════════════════════════════════════════════
        # ë = M^{-1} * (F_ext - D * ė - K * e)
        acc = self.M_inv @ (F_ext - damping_force - stiffness_force)  # (6,)

        # ═════════════════════════════════════════════════════════════
        # Step 3: 欧拉积分 - 速度
        # ═════════════════════════════════════════════════════════════
        self.de += acc * self.dt

        # ═════════════════════════════════════════════════════════════
        # Step 4: 欧拉积分 - 位置
        # ═════════════════════════════════════════════════════════════
        self.e += self.de * self.dt

        # ═════════════════════════════════════════════════════════════
        # Step 5: 计算柔顺位姿
        # ═════════════════════════════════════════════════════════════

        # 5.1 位置: 简单叠加
        compliant_pos = target_pos + self.e[:3]  # (3,)

        # 5.2 姿态: 使用指数映射
        # 在完整实现中，应该使用 pin.exp3() 或类似函数
        # 这里为了简化，假设姿态保持不变或小角度近似
        #
        # 完整实现应该是:
        # import pinocchio as pin
        # R_offset = pin.exp3(self.e[3:6])  # 旋转向量 → 旋转矩阵
        # compliant_ori = R_offset @ target_ori

        # 简化版本（仅返回目标姿态）：
        compliant_ori = target_ori  # Placeholder

        # 注意: 在实际使用中，如果需要姿态柔顺，必须实现完整的
        # SE(3) 流形积分。这通常需要 Pinocchio 库。

        return compliant_pos, compliant_ori, self.de, acc
```

**完整姿态积分实现**（使用Pinocchio）：

```python
import pinocchio as pin

def update_with_full_orientation(self, target_pos, target_ori, F_ext):
    """
    带完整姿态处理的导纳控制更新
    """
    # ... 前面相同 ...

    # Step 5: 计算柔顺位姿（完整版）

    # 5.1 位置
    compliant_pos = target_pos + self.e[:3]

    # 5.2 姿态（使用指数映射）
    # 将旋转向量转换为旋转矩阵
    R_offset = pin.exp3(self.e[3:6])  # (3, 3)

    # 姿态修正（左乘）
    compliant_ori = R_offset @ target_ori

    return compliant_pos, compliant_ori, self.de, acc
```

#### 3.4.2 完整仿真主循环

**文件**：`cartesian_admittance_control_byduco/main.py`

```python
import mujoco
import mujoco.viewer
from joint_ipd import torque_joint  # 内层位置控制器
from admittance_controller import AdmittanceController
import func
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore
import math

# =========================================================================
# 全局变量 - 绘图缓冲区
# =========================================================================
buffer_size = 500
end_x = [0] * buffer_size
end_y = [0] * buffer_size
end_z = [0] * buffer_size
ref_x = [0] * buffer_size
ref_y = [0] * buffer_size

def update_plot():
    """更新所有图表"""
    global end_x, end_y, end_z, ref_x, ref_y

    # 移位缓冲区
    end_x[:-1] = end_x[1:]
    end_y[:-1] = end_y[1:]
    end_z[:-1] = end_z[1:]
    ref_x[:-1] = ref_x[1:]
    ref_y[:-1] = ref_y[1:]

    # 获取当前真实位置
    site_id = model.site("ee_site").id
    real_pos = data.site_xpos[site_id]

    end_x[-1] = real_pos[0]
    end_y[-1] = real_pos[1]
    end_z[-1] = real_pos[2]

    # 获取当前柔顺参考位置
    ref_x[-1] = compliant_pos_global[0]
    ref_y[-1] = compliant_pos_global[1]

    # 更新曲线
    curve_x.setData(end_x)
    curve_ref_x.setData(ref_x)

    curve_y.setData(end_y)
    curve_ref_y.setData(ref_y)

    # XY轨迹图
    curve_xy_real.setData(end_x, end_y)
    curve_xy_ref.setData(ref_x, ref_y)

# =========================================================================
# 主程序
# =========================================================================
if __name__ == '__main__':
    # ---------------------------------------------------------------------
    # 1. 加载MuJoCo模型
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

    mujoco.mj_forward(model, data)

    # 获取初始位姿
    ori_init, pos_init = Robot.fk()
    ori_init = np.array(ori_init)
    pos_init = np.array(pos_init)
    print('Initial Orientation:\n', ori_init)
    print('Initial Position:', pos_init)

    # ---------------------------------------------------------------------
    # 3. 创建导纳控制器
    # ---------------------------------------------------------------------
    # 虚拟惯量、阻尼、刚度
    # 单位: kg (位置), kg·m² (姿态)
    M_adm = np.array([5, 5, 5, 1, 1, 1], dtype=np.float32)

    # 单位: N/m (位置), N·m/rad (姿态)
    K_adm = np.array([100, 100, 100, 50, 50, 50], dtype=np.float32)

    # 单位: N·s/m (位置), N·m·s/rad (姿态)
    D_adm = np.array([40, 40, 40, 5, 5, 5], dtype=np.float32)

    admit_ctrl = AdmittanceController(
        M_adm, D_adm, K_adm,
        model.opt.timestep,
        pos_init, ori_init
    )

    # ---------------------------------------------------------------------
    # 4. 内层位置控制器参数（高增益，快速跟踪柔顺轨迹）
    # ---------------------------------------------------------------------
    kj_inner = np.array([2000] * 6, dtype=np.float32)  # 高刚度
    dj_inner = np.array([90] * 6, dtype=np.float32)    # 适当阻尼

    # ---------------------------------------------------------------------
    # 5. 仿真状态变量
    # ---------------------------------------------------------------------
    last_tau = 0
    steps = 0
    body_id = model.body("link_6").id

    # 全局变量（用于绘图）
    compliant_pos_global = pos_init.copy()

    # 用于前馈速度（内层控制器）
    q_target_last = data.qpos[:].copy()
    dt = model.opt.timestep

    # ---------------------------------------------------------------------
    # 6. PyQtGraph可视化设置
    # ---------------------------------------------------------------------
    app = pg.mkQApp()
    win = pg.GraphicsLayoutWidget(
        show=True,
        title="Cartesian Admittance Control: Circle Tracking + External Force"
    )
    win.resize(1000, 300)
    pg.setConfigOptions(antialias=True)

    timer = QtCore.QTimer()

    # 第一列：X位置
    px = win.addPlot(title="Position-X (Yellow: Real, Blue: Ref)")
    px.addLegend()
    curve_x = px.plot(pen='y', name='Real X')
    curve_ref_x = px.plot(pen='b', name='Ref X')

    # 第二列：Y位置
    py = win.addPlot(title="Position-Y (Yellow: Real, Blue: Ref)")
    py.addLegend()
    curve_y = py.plot(pen='y', name='Real Y')
    curve_ref_y = py.plot(pen='b', name='Ref Y')

    # 第三列：XY轨迹
    circle_plot = win.addPlot(title='Trajectory XY')
    circle_plot.addLegend()
    curve_xy_ref = circle_plot.plot(pen='b', name='Compliant Path')
    curve_xy_real = circle_plot.plot(pen='y', name='Real Path')
    circle_plot.setAspectLocked(True)  # 锁定纵横比

    timer.timeout.connect(update_plot)
    timer.start(30)  # 30ms更新

    # ---------------------------------------------------------------------
    # 7. 名义轨迹设置
    # ---------------------------------------------------------------------
    target_pos = pos_init.copy()
    target_ori = ori_init.copy()

    # 圆周运动参数
    radius = 0.1  # 10cm半径
    center_pos = pos_init.copy()
    center_pos[0] -= radius  # 偏移中心，使初始位置在圆上

    period = 1000  # 完整圆周的步数（约2秒）

    print("Starting simulation...")
    print("External force will be applied at step 1000-1500")

    # 轨迹历史（用于可视化轨迹）
    real_path_history = []
    max_history = 500

    # ---------------------------------------------------------------------
    # 8. 主仿真循环
    # ---------------------------------------------------------------------
    while viewer.is_running():
        # -----------------------------------------------------------------
        # 8.1 更新名义目标轨迹（圆周运动）
        # -----------------------------------------------------------------
        angle = (steps / period) * 2 * np.pi
        target_pos[0] = center_pos[0] + radius * math.cos(angle)
        target_pos[1] = center_pos[1] + radius * math.sin(angle)

        # -----------------------------------------------------------------
        # 8.2 模拟外部力
        # -----------------------------------------------------------------
        simulated_force = np.zeros(6)
        if 1000 <= steps < 1500:
            # 在X方向施加15N的力
            simulated_force[0] = 15.0

        # 将模拟力应用到MuJoCo（用于物理仿真）
        data.xfrc_applied[body_id] = simulated_force
        F_ext = simulated_force.copy()

        # 注意: 在实际应用中，F_ext应该来自力传感器测量
        # 或通过关节力矩估计

        # -----------------------------------------------------------------
        # 8.3 导纳控制器更新（外层）
        # -----------------------------------------------------------------
        # 这一步计算柔顺修正后的笛卡尔轨迹
        compliant_pos, compliant_ori, _, _ = admit_ctrl.update(
            target_pos, target_ori, F_ext
        )
        compliant_pos_global = compliant_pos

        # -----------------------------------------------------------------
        # 8.4 内层位置控制（跟踪柔顺轨迹）
        # -----------------------------------------------------------------
        # 使用关节空间阻抗控制器跟踪compliant_pos
        tau, q_target, ok = torque_joint(
            Robot, data,
            kj_inner, dj_inner,
            compliant_pos, compliant_ori,
            last_tau,
            q_target_last, dt
        )

        if ok and len(q_target) > 0:
            q_target_last = q_target.copy()

        # -----------------------------------------------------------------
        # 8.5 执行控制
        # -----------------------------------------------------------------
        data.ctrl[:] = tau
        last_tau = tau.copy()

        # -----------------------------------------------------------------
        # 8.6 仿真步进
        # -----------------------------------------------------------------
        mujoco.mj_step(model, data)

        # -----------------------------------------------------------------
        # 8.7 可视化（在MuJoCo 3D窗口中）
        # -----------------------------------------------------------------
        # 获取当前真实位置
        site_id = model.site("ee_site").id
        current_real_pos = data.site_xpos[site_id].copy()

        # 更新轨迹历史（降采样）
        if steps % 5 == 0:
            real_path_history.append(current_real_pos)
            if len(real_path_history) > max_history:
                real_path_history.pop(0)

        # 清除之前的几何体
        viewer.user_scn.ngeom = 0

        # 绘制名义目标（绿色球）
        mujoco.mjv_initGeom(
            viewer.user_scn.geoms[viewer.user_scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.01, 0, 0],
            pos=target_pos,
            mat=np.eye(3).flatten(),
            rgba=[0, 1, 0, 0.5]  # 绿色
        )
        viewer.user_scn.ngeom += 1

        # 绘制柔顺参考（蓝色球）
        mujoco.mjv_initGeom(
            viewer.user_scn.geoms[viewer.user_scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.01, 0, 0],
            pos=compliant_pos,
            mat=np.eye(3).flatten(),
            rgba=[0, 0, 1, 0.5]  # 蓝色
        )
        viewer.user_scn.ngeom += 1

        # 绘制真实轨迹（黄色点）
        for point in real_path_history:
            if viewer.user_scn.ngeom >= viewer.user_scn.maxgeom:
                break

            mujoco.mjv_initGeom(
                viewer.user_scn.geoms[viewer.user_scn.ngeom],
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[0.002, 0, 0],
                pos=point,
                mat=np.eye(3).flatten(),
                rgba=[1, 1, 0, 0.6]  # 黄色
            )
            viewer.user_scn.ngeom += 1

        steps += 1
        viewer.sync()
        app.processEvents()
```

**关键数据流**：

```
名义轨迹
    │
    ├─> target_pos, target_ori
    │
    ▼
外力传感器 ──> F_ext
    │
    ▼
导纳控制器 (外层)
    │
    ├─> compliant_pos = target_pos + e
    ├─> compliant_ori = Exp(e_rot) * target_ori
    │
    ▼
关节阻抗控制器 (内层)
    │
    ├─> IK: q_target = IK(compliant_pos, compliant_ori)
    ├─> τ = M(K_p·e_q - K_d·q̇) + C + G
    │
    ▼
MuJoCo仿真
    │
    ├─> mj_step()
    │
    ▼
真实末端位置 (可视化)
```

---

## 4. 对比分析

### 4.1 控制方向对比

| 特性 | 笛卡尔阻抗控制 | 笛卡尔导纳控制 |
|------|---------------|---------------|
| **因果关系** | 位姿误差 → 笛卡尔力 | 外力 → 位姿修正 |
| **控制输入** | $e_x = x_d - x$ | $F_{ext}$ |
| **控制输出** | $\tau$ (关节力矩) | $x_{cmd}, R_{cmd}$ (位姿命令) |
| **控制律** | $\tau = J^T(Ke_x - D\dot{x}) + C + G$ | $x_{cmd} = x_{nom} + e_x$ |
| **内部状态** | 无（直接计算） | $e_x, \dot{e}_x$（积分维护） |
| **速度来源** | 外部估计 $\dot{x} = J\dot{q}$ | 内部积分维护 |

### 4.2 硬件需求对比

| 需求类型 | 阻抗控制 | 导纳控制 |
|---------|---------|---------|
| **执行器** | 力矩可控 | 位置伺服电机 |
| **传感器** | 关节位置编码器 | 关节位置编码器 + **力/力矩传感器** |
| **控制频率** | 高（500-1000 Hz） | 中（100-500 Hz） |
| **成本** | 较高 | 较低（利用现有设备） |

### 4.3 复杂度对比

| 复杂度类型 | 阻抗控制 | 导纳控制 |
|-----------|---------|---------|
| **姿态误差计算** | 复杂（$\text{Log}(R_dR^T)$） | 复杂（$\text{Log}(R_dR^T)$） |
| **姿态积分** | 无需积分 | 非常复杂（$R = \text{Exp}(\omega) \cdot R_{nom}$） |
| **雅可比计算** | 需要（$J(q)$） | 不需要（内层可能需要） |
| **控制层级** | 单层 | 双层 |
| **实现难度** | 中等 | 较高 |

### 4.4 性能对比

| 性能指标 | 阻抗控制 | 导纳控制 |
|---------|---------|---------|
| **位置精度** | 高 | 中 |
| **力控精度** | 中 | 高 |
| **柔顺性** | 被动柔顺 | 主动柔顺 |
| **响应速度** | 快 | 慢 |
| **对外力敏感度** | 低（需高增益力传感器） | 高（直接力反馈） |

### 4.5 应用场景对比

| 应用场景 | 推荐方法 | 原因 |
|---------|---------|-----|
| **精密装配** | 导纳控制 | 需要力感知和主动调整 |
| **恒力打磨** | 阻抗控制 | 需要恒定接触力 |
| **人机协作** | 导纳控制 | 安全性要求高，力反馈重要 |
| **轨迹跟踪** | 阻抗控制 | 位置精度高，响应快 |
| **柔性物体抓取** | 导纳控制 | 需要细腻力感知 |
| **碰撞检测** | 阻抗控制 | 可无力传感器实现 |

---

## 5. 参数调节指南

### 5.1 刚度参数 $K_d$ 调节

**物理意义**：笛卡尔空间的虚拟弹簧刚度。

**位置刚度**：
$$
\Delta p = \frac{F}{K_p} \quad \text{(单位: N/m)}
$$

**姿态刚度**：
$$
\Delta \phi = \frac{\tau}{K_o} \quad \text{(单位: N·m/rad)}
$$

**调节原则**：

| 目标 | 位置刚度 | 姿态刚度 | 应用 |
|------|---------|---------|------|
| **高精度** | 500-2000 N/m | 100-500 N·m/rad | 精密操作 |
| **柔顺交互** | 50-200 N/m | 10-50 N·m/rad | 人机协作 |
| **恒力控制** | 100-500 N/m | 20-100 N·m/rad | 打磨抛光 |

**各向异性刚度示例**：

```python
# 场景1: Z方向柔顺，XY方向刚硬（垂直表面操作）
K_d = np.array([
    300,  # X刚度 (N/m)
    300,  # Y刚度
    100,  # Z刚度（柔顺）
    50,   # Rx刚度 (N·m/rad)
    50,   # Ry刚度
    50    # Rz刚度
])

# 场景2: 旋转柔顺，平移刚硬（螺丝装配）
K_d = np.array([
    500,  # X刚度（刚硬）
    500,  # Y刚度（刚硬）
    500,  # Z刚度（刚硬）
    10,   # Rx刚度（柔顺）
    10,   # Ry刚度（柔顺）
    20    # Rz刚度（中等）
])
```

### 5.2 阻尼参数 $D_d$ 调节

**物理意义**：笛卡尔空间的虚拟阻尼器。

**调节原则**：

| 目标 | 位置阻尼 | 姿态阻尼 | 效果 |
|------|---------|---------|------|
| **快速响应** | 20-80 N·s/m | 5-20 N·m·s/rad | 响应快，可能振荡 |
| **稳定运行** | 80-300 N·s/m | 20-80 N·m·s/rad | 无振荡，响应慢 |
| **临界阻尼** | $2\sqrt{K_pM_p}$ | $2\sqrt{K_oM_o}$ | 最快无超调 |

**临界阻尼计算**：

```python
# 位置方向
K_p = np.array([300, 300, 100])  # N/m
M_p = np.array([5, 5, 5])         # kg
D_p_critical = 2 * np.sqrt(K_p * M_p)
print("Position Damping:", D_p_critical)
# 输出: [77.46, 77.46, 44.72] N·s/m

# 姿态方向
K_o = np.array([50, 50, 50])  # N·m/rad
M_o = np.array([1, 1, 1])      # kg·m²
D_o_critical = 2 * np.sqrt(K_o * M_o)
print("Orientation Damping:", D_o_critical)
# 输出: [14.14, 14.14, 14.14] N·m·s/rad
```

### 5.3 惯量参数 $M_d$ 调节

**物理意义**：笛卡尔空间的虚拟质量/惯量。

**调节原则**：

| 目标 | 位置惯量 | 姿态惯量 | 效果 |
|------|---------|---------|------|
| **快速响应** | 1-5 kg | 0.1-0.5 kg·m² | 响应快 |
| **缓冲冲击** | 5-20 kg | 1-5 kg·m² | 平滑 |

**调节建议**：
- 导纳控制：从较小惯量开始
- 阻抗控制：通常不显式使用 $M_d$（由机器人真实惯量决定）

### 5.4 典型参数配置

#### 场景1：精密装配（导纳控制）

```python
# 低刚度，高阻尼，中等惯量
M_adm = np.array([3, 3, 3, 0.5, 0.5, 0.5])
D_adm = np.array([60, 60, 40, 15, 15, 10])
K_adm = np.array([80, 80, 50, 20, 20, 15])
```

#### 场景2：恒力打磨（阻抗控制）

```python
# 高刚度（XY），低刚度（Z）
kc = np.array([500, 500, 100, 80, 80, 80])
dc = np.array([150, 150, 40, 30, 30, 30])
```

#### 场景3：人机协作（导纳控制）

```python
# 极低刚度，快速响应
M_adm = np.array([2, 2, 2, 0.3, 0.3, 0.3])
D_adm = np.array([30, 30, 20, 8, 8, 5])
K_adm = np.array([50, 50, 30, 10, 10, 8])
```

---

## 6. 完整仿真示例

### 6.1 对比实验：阻抗 vs 导纳

**实验目标**：对比笛卡尔空间阻抗和导纳控制在相同任务下的表现。

**实验设置**：
- 任务：圆周轨迹跟踪（半径10cm）
- 扰动：t=5s时施加15N的X方向力
- 指标：位置跟踪误差、力响应特性

**完整Python仿真代码**：

```python
import numpy as np
import matplotlib.pyplot as plt

# =========================================================================
# 仿真参数
# =========================================================================
dt = 0.001  # 1ms控制周期
T = 10.0    # 10秒仿真
N = int(T / dt)

# 笛卡尔刚度和阻尼
K = np.array([200, 200, 200, 50, 50, 50])  # N/m, N·m/rad
D = np.array([80, 80, 80, 20, 20, 20])     # N·s/m, N·m·s/rad
M = np.array([5, 5, 5, 1, 1, 1])           # kg, kg·m²

# 圆周轨迹参数
radius = 0.1  # 10cm
freq = 0.5    # 0.5 Hz
center = np.array([0.5, 0.3, 0.4])

def x_nominal(t):
    """名义轨迹（圆周）"""
    pos = center.copy()
    angle = 2 * np.pi * freq * t
    pos[0] += radius * np.cos(angle)
    pos[1] += radius * np.sin(angle)
    return pos

def F_ext(t):
    """外部扰动力"""
    F = np.zeros(6)
    if 5.0 <= t < 7.0:
        F[0] = 15.0  # 15N X方向
    return F

# =========================================================================
# 阻抗控制仿真
# =========================================================================
def simulate_impedance():
    x = center.copy()  # 当前位置
    v = np.zeros(3)    # 当前速度

    x_hist = np.zeros((N, 3))
    e_hist = np.zeros((N, 3))

    for i in range(N):
        t = i * dt
        x_d = x_nominal(t)
        e_pos = x_d - x

        # 阻抗控制律（简化，仅位置）
        F = K[:3] * e_pos - D[:3] * v
        F += F_ext(t)[:3]

        # 简化动力学（假设单位质量）
        a = F

        # 欧拉积分
        v += a * dt
        x += v * dt

        x_hist[i] = x
        e_hist[i] = e_pos

    return x_hist, e_hist

# =========================================================================
# 导纳控制仿真
# =========================================================================
def simulate_admittance():
    x = center.copy()  # 真实位置
    v = np.zeros(3)    # 真实速度
    e = np.zeros(3)    # 柔顺偏移
    ed = np.zeros(3)   # 偏移速度

    x_hist = np.zeros((N, 3))
    e_hist = np.zeros((N, 3))

    M_inv = 1.0 / M[:3]

    for i in range(N):
        t = i * dt
        x_nom = x_nominal(t)
        F = F_ext(t)[:3]

        # 导纳方程
        edd = M_inv * (F - D[:3] * ed - K[:3] * e)
        ed += edd * dt
        e += ed * dt

        # 柔顺命令
        x_cmd = x_nom + e

        # 内层位置控制（理想跟踪）
        Kp_inner = 1000.0
        Kd_inner = 100.0
        F_inner = Kp_inner * (x_cmd - x) - Kd_inner * v

        # 简化动力学
        a = F_inner + F
        v += a * dt
        x += v * dt

        x_hist[i] = x
        e_hist[i] = x_cmd - x

    return x_hist, e_hist

# =========================================================================
# 运行仿真
# =========================================================================
print("Running simulations...")
x_imp, e_imp = simulate_impedance()
x_adm, e_adm = simulate_admittance()

# =========================================================================
# 可视化
# =========================================================================
t_vec = np.arange(N) * dt
x_nom_vec = np.array([x_nominal(t) for t in t_vec])

fig = plt.figure(figsize=(14, 10))

# 子图1：X位置
ax1 = plt.subplot(3, 2, 1)
plt.plot(t_vec, x_nom_vec[:, 0], 'k--', label='Nominal', linewidth=2)
plt.plot(t_vec, x_imp[:, 0], 'b-', label='Impedance', alpha=0.7)
plt.plot(t_vec, x_adm[:, 0], 'r-', label='Admittance', alpha=0.7)
plt.axvline(5.0, color='gray', linestyle=':', alpha=0.5)
plt.axvline(7.0, color='gray', linestyle=':', alpha=0.5)
plt.ylabel('X Position [m]')
plt.legend()
plt.grid(True)
plt.title('Cartesian Control Comparison')

# 子图2：Y位置
ax2 = plt.subplot(3, 2, 2)
plt.plot(t_vec, x_nom_vec[:, 1], 'k--', linewidth=2)
plt.plot(t_vec, x_imp[:, 1], 'b-', alpha=0.7)
plt.plot(t_vec, x_adm[:, 1], 'r-', alpha=0.7)
plt.axvline(5.0, color='gray', linestyle=':', alpha=0.5)
plt.axvline(7.0, color='gray', linestyle=':', alpha=0.5)
plt.ylabel('Y Position [m]')
plt.grid(True)

# 子图3：位置误差
ax3 = plt.subplot(3, 2, 3)
plt.plot(t_vec, np.linalg.norm(e_imp, axis=1), 'b-', label='Impedance')
plt.plot(t_vec, np.linalg.norm(e_adm, axis=1), 'r-', label='Admittance')
plt.axvline(5.0, color='gray', linestyle=':', alpha=0.5)
plt.axvline(7.0, color='gray', linestyle=':', alpha=0.5)
plt.ylabel('Position Error [m]')
plt.legend()
plt.grid(True)

# 子图4：XY轨迹
ax4 = plt.subplot(3, 2, 4)
plt.plot(x_nom_vec[:, 0], x_nom_vec[:, 1], 'k--', linewidth=2, label='Nominal')
plt.plot(x_imp[:, 0], x_imp[:, 1], 'b-', alpha=0.7, label='Impedance')
plt.plot(x_adm[:, 0], x_adm[:, 1], 'r-', alpha=0.7, label='Admittance')
plt.xlabel('X [m]')
plt.ylabel('Y [m]')
plt.axis('equal')
plt.legend()
plt.grid(True)
plt.title('XY Trajectory')

# 子图5：外部力
ax5 = plt.subplot(3, 2, 5)
F_vec = np.array([F_ext(t)[0] for t in t_vec])
plt.plot(t_vec, F_vec, 'g-', linewidth=2)
plt.ylabel('External Force [N]')
plt.xlabel('Time [s]')
plt.grid(True)
plt.title('External Disturbance')

# 子图6：误差对比
ax6 = plt.subplot(3, 2, 6)
plt.plot(t_vec, e_imp[:, 0], 'b-', label='Impedance X Error', alpha=0.7)
plt.plot(t_vec, e_adm[:, 0], 'r-', label='Admittance X Error', alpha=0.7)
plt.axvline(5.0, color='gray', linestyle=':', alpha=0.5)
plt.axvline(7.0, color='gray', linestyle=':', alpha=0.5)
plt.ylabel('X Error [m]')
plt.xlabel('Time [s]')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.savefig('cartesian_control_comparison.png', dpi=150)
plt.show()

# 性能指标
print("\n" + "="*60)
print("Performance Metrics")
print("="*60)
print(f"Impedance Control:")
print(f"  Max Position Error: {np.max(np.linalg.norm(e_imp, axis=1)):.4f} m")
print(f"  RMS Position Error: {np.sqrt(np.mean(np.linalg.norm(e_imp, axis=1)**2)):.4f} m")

print(f"\nAdmittance Control:")
print(f"  Max Position Error: {np.max(np.linalg.norm(e_adm, axis=1)):.4f} m")
print(f"  RMS Position Error: {np.sqrt(np.mean(np.linalg.norm(e_adm, axis=1)**2)):.4f} m")
```

### 6.2 结果分析

**预期观察**：

1. **扰动前（t < 5s）**：
   - 阻抗：误差小，跟踪精确
   - 导纳：误差略大（双层控制延迟）

2. **扰动期间（5s ≤ t < 7s）**：
   - 阻抗：被动偏离轨迹
   - 导纳：主动吸收力，柔顺调整

3. **扰动后（t ≥ 7s）**：
   - 阻抗：快速恢复
   - 导纳：渐进恢复

---

## 7. 总结

### 7.1 核心要点

| 方面 | 笛卡尔阻抗控制 | 笛卡尔导纳控制 |
|------|---------------|---------------|
| **控制方程** | $\tau = J^T(Ke_x - D\dot{x}) + C + G$ | $M\ddot{e}_x + D\dot{e}_x + Ke_x = F_{ext}$ |
| **控制输入** | 位姿误差 $e_x$ | 外力 $F_{ext}$ |
| **控制输出** | 关节力矩 $\tau$ | 位姿命令 $(x_{cmd}, R_{cmd})$ |
| **关键难点** | 姿态误差计算 | 姿态积分 |
| **硬件需求** | 力矩执行器 | 力传感器 |
| **典型应用** | 轨迹跟踪 | 人机协作 |

### 7.2 实现关键技术

1. **姿态误差计算**：
   - $R_{err} = R_d R^T$
   - $e_o = \text{Log}(R_{err})$ (Pinocchio: `pin.log3`)

2. **姿态积分**（仅导纳控制）：
   - $R_{offset} = \text{Exp}(\omega)$ (Pinocchio: `pin.exp3`)
   - $R_{cmd} = R_{offset} \cdot R_{nominal}$

3. **雅可比映射**：
   - 速度：$\dot{x} = J\dot{q}$
   - 力矩：$\tau = J^T F$

### 7.3 参数调节建议

**阻抗控制**：
1. 从中等刚度开始：K = [200, 200, 200, 50, 50, 50]
2. 测试轨迹跟踪
3. 调节刚度：需要更硬→增大K，需要更柔顺→减小K
4. 调节阻尼：振荡→增大D
5. 施加外力测试

**导纳控制**：
1. 设置初值：M=[5,5,5,1,1,1], K=[100,100,100,50,50,50]
2. 计算临界阻尼：D = 2√(KM)
3. 测试力响应
4. 调节K控制柔顺度
5. 调节M控制响应速度

### 7.4 常见问题

| 问题 | 可能原因 | 解决方案 |
|------|---------|---------|
| 振荡 | 阻尼不足 | 增大D |
| 姿态发散 | 积分错误 | 检查exp/log实现 |
| 雅可比奇异 | 接近奇异点 | 添加阻尼项 |
| 力测量噪声 | 传感器噪声 | 低通滤波 |

---

## 参考文献

1. **机器人控制理论**
   - Siciliano, B., et al. *Robotics: Modelling, Planning and Control*. Springer, 2009.
   - Khatib, O. "A unified approach for motion and force control of robot manipulators." *IEEE Journal on Robotics and Automation*, 1987.

2. **阻抗/导纳控制**
   - Hogan, N. "Impedance Control: An Approach to Manipulation." *ASME Journal of Dynamic Systems, Measurement, and Control*, 1985.
   - Ott, C. *Cartesian Impedance Control of Redundant and Flexible-Joint Robots*. Springer, 2008.

3. **SO(3)/SE(3)流形计算**
   - Lynch, K. M., & Park, F. C. *Modern Robotics*. Cambridge University Press, 2017.
   - Pinocchio Documentation: https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/

4. **开源实现**
   - DUCO机器人控制框架
   - Drake Toolkit
   - MoveIt!

---

**文档版本**：v1.0
**最后更新**：2026-02-08
**作者**：基于cartesian_impedance_control_byduco和cartesian_admittance_control_byduco项目实现
**许可证**：MIT License
