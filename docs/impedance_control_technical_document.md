# 阻抗控制技术文档

## 目录

1. [引言](#1-引言)
2. [阻抗控制基础原理](#2-阻抗控制基础原理)
3. [导纳控制基础原理](#3-导纳控制基础原理)
4. [阻抗与导纳的关系](#4-阻抗与导纳的关系)
5. [阻抗与导纳的对比分析](#5-阻抗与导纳的对比分析)
6. [频率响应特性分析](#6-频率响应特性分析)
7. [笛卡尔空间与关节空间](#7-笛卡尔空间与关节空间)
8. [代码实现详解](#8-代码实现详解)
9. [总结](#9-总结)

---

## 1. 引言

阻抗控制(Impedance Control)是一种力/位置混合控制策略，最早由Neville Hogan在1985年提出。其核心思想是：**不直接控制力或位置，而是控制机器人末端与环境交互时的动态行为**，即机械阻抗特性。

阻抗控制的目标是使机器人表现出期望的"质量-弹簧-阻尼"(Mass-Spring-Damper)系统特性，从而实现：
- 柔顺的人机交互
- 安全的环境接触
- 稳定的力控制

---

## 2. 阻抗控制基础原理

### 2.1 机械阻抗的定义

机械阻抗(Mechanical Impedance)定义为**力与运动之间的动态关系**：

$$
\boxed{Z(s) = \frac{F(s)}{V(s)}}
$$

其中：
- $Z(s)$：机械阻抗（复数形式）
- $F(s)$：力（Laplace域）
- $V(s)$：速度（Laplace域）

### 2.2 目标阻抗模型

阻抗控制的目标是让机器人末端表现出一个虚拟的质量-弹簧-阻尼系统特性。在时域中，其动力学方程为：

$$
\boxed{M_d \ddot{e} + D_d \dot{e} + K_d e = F_{ext}}
$$

其中：
- $M_d$：期望虚拟惯量矩阵 (Desired Inertia Matrix)
- $D_d$：期望虚拟阻尼矩阵 (Desired Damping Matrix)
- $K_d$：期望虚拟刚度矩阵 (Desired Stiffness Matrix)
- $e = x_d - x$：位置误差（期望位置 - 当前位置）
- $\dot{e}$：速度误差
- $\ddot{e}$：加速度误差
- $F_{ext}$：外部交互力

### 2.3 Laplace域推导

对目标阻抗模型进行Laplace变换：

$$
M_d s^2 E(s) + D_d s E(s) + K_d E(s) = F_{ext}(s)
$$

整理得：

$$
(M_d s^2 + D_d s + K_d) E(s) = F_{ext}(s)
$$

因此，阻抗传递函数为：

$$
\boxed{Z(s) = \frac{F_{ext}(s)}{sE(s)} = \frac{F_{ext}(s)}{V(s)} = M_d s + D_d + \frac{K_d}{s}}
$$

### 2.4 阻抗控制律推导

**目标**：设计控制器使机器人末端表现出期望的阻抗特性。

**Step 1：机器人动力学模型**

刚体机器人的动力学方程为：

$$
M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau + J^T F_{ext}
$$

其中：
- $M(q)$：关节空间惯量矩阵
- $C(q, \dot{q})$：科里奥利力和离心力矩阵
- $G(q)$：重力项
- $\tau$：关节力矩输入
- $J$：雅可比矩阵
- $F_{ext}$：末端外力

**Step 2：笛卡尔空间动力学**

利用雅可比矩阵将关节空间动力学转换到笛卡尔空间：

$$
\Lambda(q)\ddot{x} + \mu(q, \dot{q})\dot{x} + \eta(q) = F + F_{ext}
$$

其中：
- $\Lambda(q) = (JM^{-1}J^T)^{-1}$：笛卡尔空间惯量矩阵
- $\mu(q, \dot{q}) = \Lambda J M^{-1} C - \Lambda \dot{J}$：笛卡尔科里奥利矩阵
- $\eta(q) = \Lambda J M^{-1} G$：笛卡尔重力项
- $F = (J^T)^{-1} \tau$：等效笛卡尔力

**Step 3：控制律设计**

设计控制力$F$使系统满足目标阻抗：

$$
F = \Lambda(q) \ddot{x}_d + \mu(q, \dot{q}) \dot{x} + \eta(q) - M_d^{-1}(D_d \dot{e} + K_d e) + F_{ext}
$$

**简化实现（笛卡尔阻抗控制）**：

在工程实践中，常用简化形式：

$$
\boxed{F_{cart} = K_d \cdot e + D_d \cdot \dot{e}}
$$

$$
\boxed{\tau = J^T F_{cart} + G(q) + C(q, \dot{q})}
$$

### 2.5 阻抗控制算法伪代码

#### 2.5.1 完整版（M-D-K三参数）

```
Algorithm: Impedance Control (Full MDK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_d, R_d          // 期望位姿
        M_d, D_d, K_d     // 虚拟惯量、阻尼、刚度矩阵 (6×6)
        Δt                // 控制周期
Output: τ                 // 关节力矩控制输出

State:  q_prev            // 上一周期关节位置（用于速度估计）
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  q_prev ← GetJointPosition()
2:
// 控制循环（每个周期执行）
3:  loop forever:
4:      // Step 1: 获取当前关节位置
5:      q ← GetJointPosition()
6:
7:      // Step 2: 估计关节速度（位置差分）
8:      q̇ ← (q - q_prev) / Δt
9:      q_prev ← q
10:
11:     // Step 3: 正向运动学
12:     (x, R) ← ForwardKinematics(q)
13:
14:     // Step 4: 计算雅可比矩阵
15:     J ← Jacobian(q)                      // 6×n 矩阵
16:
17:     // Step 5: 计算笛卡尔空间误差
18:     e_pos ← x_d - x                      // 位置误差
19:     R_err ← R_d · R^T                    // 姿态误差矩阵
20:     e_ori ← Log(R_err)                   // 旋转向量形式
21:     e ← [e_pos; e_ori]                   // 6维误差向量
22:
23:     // Step 6: 计算笛卡尔空间速度（通过雅可比）
24:     ẋ ← J · q̇                            // 6维速度向量
25:
26:     // Step 7: 完整阻抗控制律（包含虚拟惯量）
27:     // 笛卡尔空间期望加速度
28:     ẍ_d ← 0                              // 假设期望加速度为0
29:
30:     // 笛卡尔空间惯量矩阵（精确实现）
31:     M_joint ← MassMatrix(q)              // 关节空间惯量矩阵
32:     Λ ← Inverse(J · Inverse(M_joint) · J^T)
33:
34:     // 等效笛卡尔力（完整动力学）
35:     F_cart ← Λ · ẍ_d + K_d · e - D_d · ẋ
36:
37:     // Step 8: 关节力矩映射
38:     τ ← J^T · F_cart
39:
40:     // Step 9: 动力学补偿
41:     τ ← τ + Coriolis(q, q̇) + Gravity(q)
42:
43:     SendTorqueCommand(τ)
44:     Wait(Δt)
45: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**说明**：
- **第7-9行**：关节速度通过位置数值微分估计 `q̇ ≈ (q - q_prev) / Δt`
- **第24行**：笛卡尔速度通过雅可比映射计算 `ẋ = J·q̇`，无法直接测量
- **第30-32行**：完整形式包含笛卡尔空间惯量矩阵 $\Lambda$ 的计算
- 当 $\Lambda$ 与 $M_d$ 匹配时，系统能精确实现期望惯量特性
- 计算复杂度较高，需要求解 $M(q)$ 的逆

**关键实现细节**：
- 实际机器人系统通常只能获取关节位置 $q$（编码器）
- 关节速度 $q̇$ 需要通过差分或低通滤波器估计
- 可选改进：使用一阶低通滤波减少噪声：`q̇_filtered = α·q̇ + (1-α)·q̇_prev`

#### 2.5.2 简化版（D-K两参数）

```
Algorithm: Impedance Control (Simplified DK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_d, R_d          // 期望位姿
        D_d, K_d          // 虚拟阻尼、刚度矩阵 (6×6)
        Δt                // 控制周期
Output: τ                 // 关节力矩控制输出

State:  q_prev            // 上一周期关节位置
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  q_prev ← GetJointPosition()
2:
// 控制循环（每个周期执行）
3:  loop forever:
4:      // Step 1: 获取当前关节位置
5:      q ← GetJointPosition()
6:
7:      // Step 2: 估计关节速度（位置数值微分）
8:      q̇ ← (q - q_prev) / Δt
9:      q_prev ← q
10:
11:     // Step 3: 正向运动学
12:     (x, R) ← ForwardKinematics(q)
13:
14:     // Step 4: 计算雅可比矩阵
15:     J ← Jacobian(q)
16:
17:     // Step 5: 计算笛卡尔空间误差
18:     e_pos ← x_d - x
19:     R_err ← R_d · R^T
20:     e_ori ← Log(R_err)
21:     e ← [e_pos; e_ori]
22:
23:     // Step 6: 计算笛卡尔空间速度（通过雅可比映射）
24:     ẋ ← J · q̇
25:
26:     // Step 7: 简化阻抗控制律（省略虚拟惯量项）
27:     F_cart ← K_d · e - D_d · ẋ
28:
29:     // Step 8: 关节力矩映射
30:     τ ← J^T · F_cart
31:
32:     // Step 9: 动力学补偿
33:     τ ← τ + Coriolis(q, q̇) + Gravity(q)
34:
35:     SendTorqueCommand(τ)
36:     Wait(Δt)
37: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**说明**：
- **第7-9行**：关节速度估计（与完整版相同）
- **第24行**：笛卡尔速度通过雅可比计算（与完整版相同）
- **第27行**：直接使用PD控制律，省略惯量项
- 适用于大多数工程应用场景
- 系统实际惯量由机器人本体质量决定
- 计算效率高，实时性好

**与第8.2节代码对应**：
```python
# 实际代码实现
qd = np.array(sim.data.qvel[:])  # 仿真器直接提供，实际需差分
v_cart = J @ qd                   # 对应伪代码第24行
F_cart = np.multiply(k, err_cart) - np.multiply(d, v_cart)  # 第27行
```

**两种版本对比**：

| 特性 | MDK完整版 | DK简化版 |
|------|----------|----------|
| **虚拟惯量** | 可调节 | 由机器人本体决定 |
| **计算复杂度** | 高（需计算 $\Lambda$） | 低（仅PD控制） |
| **惯性响应** | 可定制化 | 固定 |
| **速度获取** | 需估计 $\dot{q}$ 和计算 $\dot{x}$ | 需估计 $\dot{q}$ 和计算 $\dot{x}$ |
| **传感器需求** | 关节位置编码器 | 关节位置编码器 |
| **适用场景** | 需要精确惯量控制 | 常规柔顺控制 |
| **工程实用性** | 较少使用 | 广泛使用 ✓ |

---

## 3. 导纳控制基础原理

### 3.1 机械导纳的定义

机械导纳(Mechanical Admittance)是阻抗的倒数，定义为**运动与力之间的动态关系**：

$$
\boxed{Y(s) = \frac{V(s)}{F(s)} = \frac{1}{Z(s)}}
$$

其中：
- $Y(s)$：机械导纳
- $V(s)$：速度响应
- $F(s)$：输入力

### 3.2 导纳控制模型

导纳控制的动力学方程同样为：

$$
\boxed{M_d \ddot{e} + D_d \dot{e} + K_d e = F_{ext}}
$$

但**求解方向相反**：

$$
\ddot{e} = M_d^{-1}(F_{ext} - D_d \dot{e} - K_d e)
$$

### 3.3 导纳传递函数推导

从时域方程出发：

$$
M_d \ddot{e} + D_d \dot{e} + K_d e = F_{ext}
$$

进行Laplace变换（假设零初始条件）：

$$
M_d s^2 E(s) + D_d s E(s) + K_d E(s) = F_{ext}(s)
$$

解出位置响应：

$$
E(s) = \frac{F_{ext}(s)}{M_d s^2 + D_d s + K_d}
$$

速度响应：

$$
V(s) = s E(s) = \frac{s \cdot F_{ext}(s)}{M_d s^2 + D_d s + K_d}
$$

因此，**导纳传递函数**为：

$$
\boxed{Y(s) = \frac{V(s)}{F_{ext}(s)} = \frac{s}{M_d s^2 + D_d s + K_d}}
$$

**位置/力传递函数**：

$$
\boxed{H(s) = \frac{E(s)}{F_{ext}(s)} = \frac{1}{M_d s^2 + D_d s + K_d}}
$$

### 3.4 导纳控制实现

**离散时间实现（欧拉积分）**：

**Step 1**：计算加速度
$$
\ddot{e}[k] = M_d^{-1}(F_{ext}[k] - D_d \dot{e}[k-1] - K_d e[k-1])
$$

**Step 2**：速度积分
$$
\dot{e}[k] = \dot{e}[k-1] + \ddot{e}[k] \cdot \Delta t
$$

**Step 3**：位置积分
$$
e[k] = e[k-1] + \dot{e}[k] \cdot \Delta t
$$

**Step 4**：计算输出位置
$$
x_{cmd} = x_{nominal} + e[k]
$$

### 3.5 导纳控制算法伪代码

#### 3.5.1 完整版（M-D-K三参数）

```
Algorithm: Admittance Control (Full MDK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_nominal, R_nominal  // 名义轨迹位姿
        M_d, D_d, K_d         // 虚拟惯量、阻尼、刚度矩阵 (6×6)
        F_ext                 // 外部力测量值 (6×1)
        Δt                    // 控制周期
Output: x_cmd, R_cmd          // 柔顺修正后的位姿命令

State:  e, ė                  // 柔性偏移量及其速度 (6×1)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  M_inv ← Inverse(M_d)
2:  e ← [0, 0, 0, 0, 0, 0]^T           // 位置和姿态偏移
3:  ė ← [0, 0, 0, 0, 0, 0]^T           // 速度偏移
4:
// 控制循环（每个周期执行）
5:  loop forever:
6:      // Step 1: 读取外部力
7:      F_ext ← ReadForceSensor()      // [Fx, Fy, Fz, τx, τy, τz]^T
8:
9:      // Step 2: 计算阻尼力和弹簧力
10:     F_damping ← D_d · ė             // 阻尼力
11:     F_stiffness ← K_d · e           // 弹簧力
12:
13:     // Step 3: 计算加速度（导纳方程）
14:     // M_d · ë = F_ext - D_d · ė - K_d · e
15:     ë ← M_inv · (F_ext - F_damping - F_stiffness)
16:
17:     // Step 4: 欧拉积分 - 速度
18:     ė ← ė + ë · Δt
19:
20:     // Step 5: 欧拉积分 - 位置
21:     e ← e + ė · Δt
22:
23:     // Step 6: 计算输出位姿
24:     // 位置叠加
25:     x_cmd ← x_nominal + e[0:2]      // 位置修正
26:
27:     // 姿态叠加（使用指数映射）
28:     R_offset ← Exp(e[3:5])          // 旋转向量 → 旋转矩阵
29:     R_cmd ← R_offset · R_nominal    // 姿态修正
30:
31:     // Step 7: 输出控制命令
32:     SendPositionCommand(x_cmd, R_cmd)
33:
34:     Wait(Δt)
35: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**说明**：
- **第15行**：完整的二阶系统动力学，包含虚拟惯量 $M_d$
- **关键特性**：速度 `ė` 是**内部状态变量**，通过积分计算，不是外部测量
- **虚拟惯量作用**：
  - 影响系统的瞬态响应速度
  - 增大 $M_d$ → 位置变化更平滑，但响应变慢
  - 减小 $M_d$ → 响应快速，但可能产生抖动
- **适用场景**：需要精确控制动态响应特性的应用

**与阻抗控制的区别**：
- 阻抗控制：需要估计笛卡尔速度 `ẋ`（通过雅可比和关节速度）
- 导纳控制：速度 `ė` 由控制器内部维护，仅需力传感器

**与第8.1节代码对应**：
```python
# 实际代码实现
damping_force = self.D @ self.de  # self.de 是内部状态，不是测量值
dd_e = self.M_inv @ (F_ext - damping_force - stiffness_force)
self.de += dd_e * self.dt         # 速度通过积分更新
```

#### 3.5.2 简化版（D-K两参数）

```
Algorithm: Admittance Control (Simplified DK Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Input:  x_nominal, R_nominal  // 名义轨迹位姿
        D_d, K_d              // 虚拟阻尼、刚度矩阵 (6×6)
        F_ext                 // 外部力测量值 (6×1)
        Δt                    // 控制周期
Output: x_cmd, R_cmd          // 柔顺修正后的位姿命令

State:  e, ė                  // 柔性偏移量及其速度 (6×1)
─────────────────────────────────────────────────────────────
// 初始化（仅执行一次）
1:  e ← [0, 0, 0, 0, 0, 0]^T
2:  ė ← [0, 0, 0, 0, 0, 0]^T
3:
// 控制循环（每个周期执行）
4:  loop forever:
5:      // Step 1: 读取外部力
6:      F_ext ← ReadForceSensor()
7:
8:      // Step 2: 计算速度（一阶系统，省略惯量）
9:      // D_d · ė + K_d · e = F_ext
10:     // ė = D_d^(-1) · (F_ext - K_d · e)
11:     ė ← Inverse(D_d) · (F_ext - K_d · e)
12:
13:     // Step 3: 位置积分
14:     e ← e + ė · Δt
15:
16:     // Step 4: 计算输出位姿
17:     x_cmd ← x_nominal + e[0:2]
18:     R_offset ← Exp(e[3:5])
19:     R_cmd ← R_offset · R_nominal
20:
21:     // Step 5: 输出控制命令
22:     SendPositionCommand(x_cmd, R_cmd)
23:
24:     Wait(Δt)
25: end loop
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**说明**：
- **第9-11行**：简化为一阶系统，省略加速度积分
- **关键特性**：速度 `ė` 仍是**内部状态**，但直接从力计算，不需要加速度积分
- **动力学特性**：
  - 直接从力计算速度：$\dot{e} = D_d^{-1}(F_{ext} - K_d \cdot e)$
  - 系统表现为"阻尼-弹簧"模型，无惯性环节
  - 响应速度由阻尼系数决定
- **优势**：
  - 计算量更小（少一次积分）
  - 参数调节更简单（仅2个参数）
  - 稳定性更好（一阶系统天然稳定）
  - **无需速度测量**，只需力传感器和位置命令
- **适用场景**：低速操作、装配任务、人机协作

**实现注意**：
- 第11行求 `D_d^(-1)` 可能数值不稳定，实际可用 `solve(D_d, F_ext - K_d·e)`
- 如果 $D_d$ 是对角矩阵，可直接逐元素相除：`ė[i] = (F_ext[i] - K_d[i]·e[i]) / D_d[i]`

#### 3.5.3 超简化版（仅K参数）

对于某些应用，甚至可以省略阻尼项，仅保留刚度：

```
Algorithm: Admittance Control (K-Only Version)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
1:  F_ext ← ReadForceSensor()
2:  e ← K_d^(-1) · F_ext          // 准静态近似: K·e = F
3:  x_cmd ← x_nominal + e[0:2]
4:  SendPositionCommand(x_cmd)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
```

**说明**：
- 纯弹性响应，无动态特性
- 适用于准静态力控制（如恒力打磨）
- 可能产生振荡，需谨慎使用

**三种版本对比**：

| 特性 | MDK完整版 | DK简化版 | K超简化版 |
|------|----------|----------|----------|
| **系统阶数** | 二阶（质量-弹簧-阻尼） | 一阶（弹簧-阻尼） | 零阶（纯弹簧） |
| **状态变量** | $e, \dot{e}$（内部维护） | $e, \dot{e}$（内部维护） | $e$ |
| **速度获取** | **内部积分**，无需测量 | **内部计算**，无需测量 | 无速度状态 |
| **传感器需求** | 力传感器 | 力传感器 | 力传感器 |
| **响应特性** | 有惯性、超调、振荡 | 一阶延迟、无超调 | 瞬时响应 |
| **稳定性** | 需合理调参 | 天然稳定 | 易振荡 |
| **计算复杂度** | 高（两次积分） | 中（一次积分） | 低（代数计算） |
| **工程实用性** | 精密动态任务 | **最常用** ✓ | 准静态任务 |
| **典型应用** | 高速碰撞缓冲 | 装配、协作 | 恒力打磨 |

**参数调节指南**：

1. **DK版本调参步骤**：
   - 先设置刚度 $K_d$：根据期望的静态柔顺度（$\Delta x = F/K$）
   - 再设置阻尼 $D_d$：从小到大调节，直到消除振荡
   - 经验公式：$D_d \approx 2\sqrt{K_d \cdot M_{robot}}$（临界阻尼）

2. **MDK版本调参步骤**：
   - 额外设置虚拟质量 $M_d$：
     - 小于机器人实际质量 → 加快响应
     - 大于机器人实际质量 → 增强缓冲
   - 阻尼需重新调节：$D_d = 2\xi\sqrt{K_d \cdot M_d}$（$\xi$ 为阻尼比）

**阻抗控制 vs 导纳控制：速度处理对比**

| 对比项 | 阻抗控制 | 导纳控制 |
|--------|----------|----------|
| **速度来源** | 外部估计（关节速度差分） | 内部状态（积分维护） |
| **速度计算** | $\dot{x} = J \cdot \dot{q}$ <br> $\dot{q} \approx (q-q_{prev})/\Delta t$ | $\dot{e}$ 通过 $\ddot{e}$ 积分得到 <br> （MDK版）或直接计算（DK版） |
| **是否需要测量速度** | 是（需估计关节速度） | 否（完全内部维护） |
| **对噪声敏感度** | 高（差分放大噪声） | 低（积分平滑噪声） |
| **需要额外滤波** | 是（建议低通滤波 $\dot{q}$） | 否 |
| **实现复杂度** | 高 | 低 |

**实践建议**：
- **阻抗控制**：如果位置编码器噪声大，必须对 $\dot{q}$ 进行滤波
  ```
  q̇_raw = (q - q_prev) / Δt
  q̇_filtered = α · q̇_raw + (1-α) · q̇_prev  // α ≈ 0.1-0.3
  ```
- **导纳控制**：无需担心速度噪声，控制器内部自然平滑

---

## 4. 阻抗与导纳的关系

### 4.1 数学互逆关系

阻抗和导纳在数学上是**互为倒数**的关系：

$$
\boxed{Z(s) \cdot Y(s) = 1}
$$

$$
\boxed{Y(s) = \frac{1}{Z(s)}, \quad Z(s) = \frac{1}{Y(s)}}
$$

### 4.2 传递函数对比

| 类型 | 传递函数 | 输入 | 输出 |
|------|----------|------|------|
| **阻抗** | $Z(s) = M_d s + D_d + \frac{K_d}{s}$ | 速度 $V(s)$ | 力 $F(s)$ |
| **导纳** | $Y(s) = \frac{s}{M_d s^2 + D_d s + K_d}$ | 力 $F(s)$ | 速度 $V(s)$ |

### 4.3 频域转换公式

将阻抗转换为导纳：

$$
Z(s) = M_d s + D_d + \frac{K_d}{s} = \frac{M_d s^2 + D_d s + K_d}{s}
$$

$$
Y(s) = \frac{1}{Z(s)} = \frac{s}{M_d s^2 + D_d s + K_d}
$$

在频域($s = j\omega$)：

$$
Z(j\omega) = j\omega M_d + D_d + \frac{K_d}{j\omega} = D_d + j\left(\omega M_d - \frac{K_d}{\omega}\right)
$$

导纳的频率响应：

$$
Y(j\omega) = \frac{j\omega}{-\omega^2 M_d + j\omega D_d + K_d}
$$

---

## 5. 阻抗与导纳的对比分析

### 5.1 因果关系对比

| 特性 | 阻抗控制 (Impedance Control) | 导纳控制 (Admittance Control) |
|------|------------------------------|-------------------------------|
| **因果关系** | 运动 → 力 | 力 → 运动 |
| **输入** | 位置/速度误差 | 外力 $F_{ext}$ |
| **输出** | 控制力/力矩 | 位置修正量 |
| **控制方式** | 直接力控制 | 位置控制 |

### 5.2 硬件需求对比

| 特性 | 阻抗控制 | 导纳控制 |
|------|----------|----------|
| **执行器要求** | 力矩可控执行器(力控型) | 位置伺服执行器(位控型) |
| **传感器要求** | 可选力传感器 | **必须**有力传感器 |
| **典型执行器** | 力矩电机、SEA、直驱电机 | 工业伺服电机 |

### 5.3 控制架构对比

**阻抗控制架构**：
```
期望轨迹 ──┐
           ├── 阻抗控制器 ──→ 力/力矩 ──→ 机器人 ──→ 位置
外部力 ────┘                                    ↑
                                                └── 反馈
```

**导纳控制架构**：
```
                    ┌─────────────────────────────────┐
                    │                                 │
期望轨迹 ──→ (+) ──→│ 导纳控制器 ──→ 位置命令 ──→ 位置控制器 ──→ 机器人
             ↑      │                                 │
             │      └─────────────────────────────────┘
             │                                        ↓
             └────────── 柔性位置修正 ←── 力传感器 ←──┘
```

### 5.4 适用场景对比

| 场景 | 推荐方法 | 原因 |
|------|----------|------|
| **精密装配** | 导纳控制 | 需要精确力控和位置调整 |
| **抛光打磨** | 阻抗控制 | 力控制主导，环境刚度高 |
| **人机协作** | 导纳控制 | 安全性要求高，使用现有位控驱动 |
| **碰撞检测** | 阻抗控制 | 可不需力传感器，利用力矩反馈 |
| **软环境接触** | 阻抗控制 | 环境刚度低于机器人刚度 |
| **刚性环境接触** | 导纳控制 | 环境刚度高于机器人刚度 |

### 5.5 稳定性分析

**与环境耦合时的稳定性**：

设环境为纯弹簧模型：$F_{env} = K_e \cdot x$

**阻抗控制**：
- 机器人阻抗：$Z_r = M_d s + D_d + \frac{K_d}{s}$
- 环境阻抗：$Z_e = \frac{K_e}{s}$
- 耦合系统稳定性由 $Z_r + Z_e$ 决定

**导纳控制**：
- 需要额外的位置控制器
- 稳定性分析更复杂，需考虑内外环动态

---

## 6. 频率响应特性分析

### 6.1 阻抗的频率依赖性

阻抗控制系统的频率响应具有显著的**频率依赖特性**。这可以从阻抗传递函数的频域分析中清晰看出。

**阻抗在频域的表达式**：

令 $s = j\omega$（其中 $j = \sqrt{-1}$，$\omega$ 为角频率）：

$$
Z(j\omega) = M_d \cdot j\omega + D_d + \frac{K_d}{j\omega}
$$

$$
\boxed{Z(j\omega) = D_d + j\left(\omega M_d - \frac{K_d}{\omega}\right)}
$$

**阻抗幅值**：

$$
|Z(j\omega)| = \sqrt{D_d^2 + \left(\omega M_d - \frac{K_d}{\omega}\right)^2}
$$

### 6.2 低频响应分析（弹性主导）

当 $\omega \to 0$（低频）时：

$$
\lim_{\omega \to 0} Z(j\omega) = D_d + j\left(\omega M_d - \frac{K_d}{\omega}\right)
$$

由于 $\frac{K_d}{\omega} \gg \omega M_d$ 当 $\omega$ 很小时：

$$
\boxed{Z(j\omega) \approx D_d - j\frac{K_d}{\omega}}
$$

**阻抗幅值近似**：

$$
|Z(j\omega)| \approx \frac{K_d}{\omega} \quad (\omega \to 0)
$$

**物理解释**：
- 低频时，阻抗主要由**刚度项** $\frac{K_d}{\omega}$ 决定
- 刚度项以 $\frac{1}{\omega}$ 的速率随频率增加而减小
- **低频力主要被弹性（刚度）吸收**，系统表现为弹簧特性
- 慢速外力会导致稳态位移，位移量由刚度决定：$e = \frac{F_{ext}}{K_d}$

### 6.3 高频响应分析（惯性主导）

当 $\omega \to \infty$（高频）时：

$$
\lim_{\omega \to \infty} Z(j\omega) = D_d + j\left(\omega M_d - \frac{K_d}{\omega}\right)
$$

由于 $\omega M_d \gg \frac{K_d}{\omega}$ 当 $\omega$ 很大时：

$$
\boxed{Z(j\omega) \approx D_d + j\omega M_d}
$$

**阻抗幅值近似**：

$$
|Z(j\omega)| \approx \omega M_d \quad (\omega \to \infty)
$$

**物理解释**：
- 高频时，阻抗主要由**惯量项** $\omega M_d$ 决定
- 惯量项以 $\omega$ 的速率随频率增加而增大
- **高频力主要被惯性（质量）吸收**，系统表现为质量特性
- 快速冲击力被虚拟质量"缓冲"，加速度由质量决定：$\ddot{e} = \frac{F_{ext}}{M_d}$

### 6.4 中频响应（阻尼主导）

在**共振频率**附近：

$$
\omega_n = \sqrt{\frac{K_d}{M_d}}
$$

此时 $\omega M_d = \frac{K_d}{\omega}$，两项相互抵消：

$$
Z(j\omega_n) = D_d
$$

**物理解释**：
- 在共振频率处，阻抗仅由阻尼项决定
- 阻尼是系统能量耗散的主要途径
- 阻尼系数直接决定共振峰的大小

### 6.5 频率响应特性总结

下图展示阻抗幅值随频率变化的Bode图特性：

```
     |Z(jω)|
        ↑
        │
        │   ↖ K/ω (刚度主导)
        │     ↖
        │       ↖
        │         ↘ D (阻尼)
        │           ↘
        │             ↗ ωM (惯量主导)
        │           ↗
        │         ↗
        └─────────────────────────→ ω (频率)
              ↑
              ω_n = √(K/M)
            (共振频率)
```

**三个频率区域**：

| 频率范围 | 主导参数 | 物理行为 | 阻抗特性 |
|----------|----------|----------|----------|
| $\omega < \omega_n$ | 刚度 $K_d$ | 弹簧 | $\|Z\| \propto \frac{1}{\omega}$ |
| $\omega \approx \omega_n$ | 阻尼 $D_d$ | 阻尼器 | $\|Z\| \approx D_d$ |
| $\omega > \omega_n$ | 惯量 $M_d$ | 质量 | $\|Z\| \propto \omega$ |

### 6.6 工程设计启示

1. **低频场景（如缓慢接触、准静态操作）**：
   - 主要调节刚度 $K_d$ 来控制接触力
   - 增大刚度使系统更"硬"，减小刚度使系统更"软"

2. **高频场景（如碰撞、冲击）**：
   - 主要调节虚拟质量 $M_d$ 来缓冲冲击
   - 减小质量使系统响应更快，增大质量使系统更"稳重"

3. **共振抑制**：
   - 增大阻尼 $D_d$ 可降低共振峰
   - 临界阻尼条件：$D_d = 2\sqrt{K_d M_d}$

---

## 7. 笛卡尔空间与关节空间

### 7.1 空间定义

**关节空间 (Joint Space)**：
- 以机器人各关节角度 $q = [q_1, q_2, ..., q_n]^T$ 为坐标
- 维度等于自由度数（对于6轴机器人，$n = 6$）
- 直接对应执行器控制变量

**笛卡尔空间 (Cartesian Space / Task Space)**：
- 以末端执行器的位置 $p = [x, y, z]^T$ 和姿态 $R$ 为坐标
- 位姿通常表示为6维向量：$[x, y, z, \phi, \theta, \psi]^T$ 或 SE(3)群元素
- 直接对应任务描述

### 7.2 运动学关系

**正向运动学 (Forward Kinematics)**：

$$
x = f(q)
$$

从关节空间映射到笛卡尔空间。

**逆向运动学 (Inverse Kinematics)**：

$$
q = f^{-1}(x)
$$

从笛卡尔空间映射到关节空间（可能有多解或无解）。

**速度映射 - 雅可比矩阵**：

$$
\boxed{\dot{x} = J(q) \dot{q}}
$$

其中 $J(q)$ 是 $6 \times n$ 的雅可比矩阵。

**力映射 - 雅可比转置**：

$$
\boxed{\tau = J^T(q) F_{ext}}
$$

笛卡尔空间的力通过雅可比转置映射到关节力矩。

### 7.3 动力学对比

**关节空间动力学**：

$$
M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau
$$

**笛卡尔空间动力学**：

$$
\Lambda(x)\ddot{x} + \mu(x, \dot{x})\dot{x} + \eta(x) = F
$$

其中：
$$
\Lambda = (J M^{-1} J^T)^{-1}
$$

### 7.4 阻抗控制空间选择对比

| 特性 | 关节空间阻抗控制 | 笛卡尔空间阻抗控制 |
|------|------------------|-------------------|
| **控制变量** | 关节角度 $q$ | 末端位姿 $x$ |
| **误差定义** | $e_q = q_d - q$ | $e_x = x_d - x$ |
| **力矩计算** | $\tau = M(q)(K_p e_q - K_d \dot{q}) + C + G$ | $\tau = J^T(K_p e_x + K_d \dot{e}_x) + C + G$ |
| **需要IK** | 是（将笛卡尔轨迹转为关节轨迹） | 否（直接在笛卡尔空间计算） |
| **奇异性** | 无奇异问题 | 雅可比矩阵可能奇异 |
| **物理直观性** | 较差（关节空间柔顺） | 较好（末端柔顺行为直观） |
| **计算复杂度** | 较低 | 较高（需计算雅可比及其导数） |
| **典型应用** | 关节柔顺、振动抑制 | 接触任务、力控操作 |

### 7.5 姿态误差计算

**关节空间**：
$$
e_q = q_{target} - q_{current}
$$

**笛卡尔空间 - 位置误差**：
$$
e_p = p_d - p
$$

**笛卡尔空间 - 姿态误差**（使用旋转向量）：
$$
R_{err} = R_d \cdot R^T
$$
$$
e_o = \log(R_{err}) \quad \text{(旋转向量形式)}
$$

---

## 8. 代码实现详解

### 8.1 导纳控制核心实现

**文件**：`cartesian_admittance_control_byduco/cartesian_admittance_sdk/admittance_control/core.py`

```python
class AdmittanceController:
    """
    笛卡尔空间导纳控制器 (Cartesian Admittance Controller)

    控制律: M * dd_e + D * d_e + K * e = F_ext
    其中 e 是 "柔性偏移量" (Compliance Error)。

    最终输出位姿:
    Pos_cmd = Pos_nominal + e_pos
    Ori_cmd = Integrate(Ori_nominal, e_rot_vel)
    """
```

**初始化参数**：

```python
def __init__(self, M: np.ndarray, D: np.ndarray, K: np.ndarray, dt: float):
    # 参数处理，确保是矩阵形式
    self.M = np.diag(M) if M.ndim == 1 else M  # 虚拟质量矩阵 (6x6)
    self.D = np.diag(D) if D.ndim == 1 else D  # 虚拟阻尼矩阵 (6x6)
    self.K = np.diag(K) if K.ndim == 1 else K  # 虚拟刚度矩阵 (6x6)
    self.dt = dt  # 控制周期

    # 预计算 M 的逆，提高实时性
    self.M_inv = np.linalg.inv(self.M + np.eye(6) * 1e-6)

    # 内部状态：偏移量(e)及其导数(de)
    self.e = np.zeros(6)   # [x, y, z, rx, ry, rz] 位置和姿态偏移
    self.de = np.zeros(6)  # 速度偏移
```

**控制更新逻辑**：

```python
def update(self, nominal_pos, nominal_ori, F_ext):
    # Step 1: 计算加速度 dd_e
    # 根据导纳方程: M * dd_e = F_ext - D * d_e - K * e
    damping_force = self.D @ self.de      # D * d_e
    stiffness_force = self.K @ self.e     # K * e
    dd_e = self.M_inv @ (F_ext - damping_force - stiffness_force)

    # Step 2: 欧拉积分
    self.de += dd_e * self.dt  # 速度积分
    self.e += self.de * self.dt  # 位置积分

    # Step 3: 计算输出位姿
    compliant_pos = nominal_pos + self.e[:3]  # 位置叠加

    # 姿态叠加: R_compliant = Exp(e_rot) * R_nominal
    R_offset = axis_angle_to_rotation_matrix(self.e[3:6])
    compliant_ori = R_offset @ nominal_ori

    return compliant_pos, compliant_ori, self.de
```

**数学对应**：

| 代码 | 数学公式 |
|------|----------|
| `damping_force = self.D @ self.de` | $D_d \cdot \dot{e}$ |
| `stiffness_force = self.K @ self.e` | $K_d \cdot e$ |
| `dd_e = self.M_inv @ (F_ext - damping_force - stiffness_force)` | $\ddot{e} = M_d^{-1}(F_{ext} - D_d\dot{e} - K_de)$ |
| `self.de += dd_e * self.dt` | $\dot{e}[k] = \dot{e}[k-1] + \ddot{e} \cdot \Delta t$ |
| `self.e += self.de * self.dt` | $e[k] = e[k-1] + \dot{e} \cdot \Delta t$ |

---

### 8.2 笛卡尔空间阻抗控制实现

**文件**：`cartesian_impedance_control_byduco/cartesian_ipd.py`

```python
def torque_cartesian(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    笛卡尔空间阻抗控制力矩计算

    控制律: F = K * (x_d - x) - D * v
           τ = J^T * F + G(q) + C(q,q̇)
    """
```

**核心计算步骤**：

```python
# 1. 获取当前状态
q = np.array(sim.data.qpos[:])   # 关节位置
qd = np.array(sim.data.qvel[:])  # 关节速度

# 2. 获取雅可比矩阵
J = np.array(robot.jacobian())  # 6xN 矩阵

# 3. 正向运动学获取当前位姿
current_rot, current_pos = robot.fk()

# 4. 计算笛卡尔空间误差
# 位置误差
pos_err = desired_pos.flatten() - current_pos

# 姿态误差（使用旋转向量表示）
R_err = desired_ori @ current_rot.T
ori_err = pin.log3(R_err)  # 旋转矩阵转旋转向量

# 组合误差向量 (6,)
err_cart = np.concatenate([pos_err, ori_err])

# 5. 计算笛卡尔速度
v_cart = J @ qd

# 6. 阻抗控制律
F_cart = np.multiply(k, err_cart) - np.multiply(d, v_cart)

# 7. 力矩映射
tau = J.T @ F_cart

# 8. 动力学补偿
tau += robot.gravity_torque()
tau += robot.coriolis()
```

**数学对应**：

| 代码 | 数学公式 |
|------|----------|
| `pos_err = desired_pos - current_pos` | $e_p = x_d - x$ |
| `R_err = desired_ori @ current_rot.T` | $R_{err} = R_d \cdot R^T$ |
| `ori_err = pin.log3(R_err)` | $e_o = \log(R_{err})$ |
| `v_cart = J @ qd` | $\dot{x} = J\dot{q}$ |
| `F_cart = k * err_cart - d * v_cart` | $F = K_d \cdot e - D_d \cdot \dot{x}$ |
| `tau = J.T @ F_cart` | $\tau = J^T F$ |
| `tau += gravity + coriolis` | $\tau_{total} = J^T F + G(q) + C(q,\dot{q})$ |

---

### 8.3 关节空间阻抗控制实现

**文件**：`joint_impedance_control_byduco/joint_ipd.py`

```python
def torque_joint(robot, sim, k, d, desired_pos, desired_ori, tau_last):
    """
    关节空间阻抗控制力矩计算

    控制律: τ = M(q) * (Kp * e - Kd * qd) + C(q,q̇) + G(q)
    """
```

**核心计算步骤**：

```python
# 1. 获取当前状态
q = np.array(sim.data.qpos[:])
qd = np.array(sim.data.qvel[:])

# 2. 逆运动学求解目标关节配置
q_target = robot.ik(q, desired_pos.flatten(), desired_ori)

# 3. 计算关节误差
q_err = q_target - q

# 4. 获取惯量矩阵
M = np.array(robot.mass_matrix())

# 5. 阻抗控制律
tau_acc = np.multiply(k, q_err) - np.multiply(d, qd)

# 6. 惯量加权
tau = M @ tau_acc

# 7. 动力学补偿
tau += robot.coriolis()
tau += robot.gravity_torque()
```

**数学对应**：

| 代码 | 数学公式 |
|------|----------|
| `q_target = robot.ik(...)` | $q_d = IK(x_d, R_d)$ |
| `q_err = q_target - q` | $e_q = q_d - q$ |
| `tau_acc = k * q_err - d * qd` | $\ddot{q}_d = K_p \cdot e_q - K_d \cdot \dot{q}$ |
| `tau = M @ tau_acc` | $\tau = M(q) \cdot \ddot{q}_d$ |
| `tau += coriolis + gravity` | $\tau_{total} = M(q)\ddot{q}_d + C(q,\dot{q}) + G(q)$ |

---

### 8.4 简化导纳控制器

**文件**：`admittance_control/src/compliance_control/admittance_control/admittance_controller.py`

这是一个更简洁的导纳控制器实现，仅处理3维位置：

```python
class AdmittanceController:
    def __init__(self, m: float, c: float, k: float, dt=0.001):
        self._m = m  # 标量质量
        self._c = c  # 标量阻尼
        self._k = k  # 标量刚度
        self._dt = dt
        self._x = np.zeros(6)  # [x, y, z, dx, dy, dz] 状态向量
        self._dx = np.zeros(6)
        self._f0 = np.zeros(6)  # 力偏置（用于抵消初始力）
```

**状态方程实现**：

```python
def _mdl_derivatives(self, u: np.ndarray):
    # 状态向量: x = [position(3), velocity(3)]
    # 位置导数 = 速度
    self._dx[:3] = self._x[3:6]

    # 速度导数 = (力 - 偏置力 - 阻尼力 - 弹簧力) / 质量
    self._dx[3:6] = (u[0:3] - self._f0[0:3] -
                     self._c * self._x[3:6] -  # 阻尼项
                     self._k * self._x[:3]) / self._m  # 刚度项
```

这实现了标准的二阶系统状态空间形式：

$$
\begin{bmatrix} \dot{x} \\ \ddot{x} \end{bmatrix} =
\begin{bmatrix} 0 & I \\ -\frac{K}{M} & -\frac{C}{M} \end{bmatrix}
\begin{bmatrix} x \\ \dot{x} \end{bmatrix} +
\begin{bmatrix} 0 \\ \frac{1}{M} \end{bmatrix} F
$$

---

### 8.5 代码架构总结

```
┌─────────────────────────────────────────────────────────────────────┐
│                        MuJoCo 仿真环境                               │
│  ┌──────────────────────────────────────────────────────────────┐   │
│  │ model/scene.xml + model/duco.xml                             │   │
│  │ - 物理引擎仿真                                                │   │
│  │ - 提供 qpos, qvel 状态                                        │   │
│  │ - 接收 ctrl 力矩输入                                          │   │
│  └──────────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────────┘
                                   │
                        ┌──────────┴──────────┐
                        ▼                     ▼
┌────────────────────────────┐    ┌────────────────────────────┐
│   func.py (Robot类)         │    │   力传感器数据               │
│  - 正向运动学 fk()           │    │   F_ext (外力测量)           │
│  - 逆运动学 ik()             │    └──────────────┬─────────────┘
│  - 雅可比矩阵 jacobian()     │                   │
│  - 惯量矩阵 mass_matrix()    │                   │
│  - 重力力矩 gravity_torque() │                   │
│  - 科氏力 coriolis()         │                   │
│  (基于 Pinocchio 库)         │                   │
└────────────┬───────────────┘                   │
             │                                    │
             ▼                                    ▼
┌────────────────────────────────────────────────────────────────────┐
│                        控制器选择                                    │
│  ┌─────────────────┐  ┌─────────────────┐  ┌─────────────────────┐ │
│  │ joint_ipd.py    │  │ cartesian_ipd.py│  │ admittance/core.py  │ │
│  │ 关节阻抗控制     │  │ 笛卡尔阻抗控制  │  │ 笛卡尔导纳控制       │ │
│  │                 │  │                 │  │                     │ │
│  │ τ=M(Kp·e-Kd·qd) │  │ F=K·e-D·v       │  │ M·ë+D·ė+K·e=F_ext   │ │
│  │   +C+G          │  │ τ=J^T·F+C+G     │  │ x_cmd=x_nom+e       │ │
│  └─────────────────┘  └─────────────────┘  └─────────────────────┘ │
│         输出: τ              输出: τ              输出: x_cmd       │
└────────────────────────────────────────────────────────────────────┘
                                   │
                                   ▼
                        ┌────────────────────┐
                        │   main.py          │
                        │   仿真主循环         │
                        │   实时绘图 (PyQtGraph)│
                        └────────────────────┘
```

---

## 9. 总结

### 9.1 核心概念回顾

| 概念 | 定义 | 公式 |
|------|------|------|
| **机械阻抗** | 力/速度比 | $Z = F/V$ |
| **机械导纳** | 速度/力比 | $Y = V/F = 1/Z$ |
| **目标阻抗模型** | 虚拟质量-弹簧-阻尼系统 | $M\ddot{e}+D\dot{e}+Ke=F_{ext}$ |

### 9.2 选择指南

```
                    是否有力矩可控执行器?
                           │
             ┌─────────────┴─────────────┐
             │                           │
            是                          否
             │                           │
             ▼                           ▼
       阻抗控制                     导纳控制
    (直接力控制)                  (位置控制+力反馈)
             │                           │
             ▼                           ▼
    环境刚度 vs 机器人刚度?        必须有力传感器
             │
    ┌────────┴────────┐
    │                 │
  环境软            环境硬
    │                 │
    ▼                 ▼
 阻抗控制         导纳控制
```

### 9.3 参数调节建议

| 参数 | 增大效果 | 减小效果 | 调节场景 |
|------|----------|----------|----------|
| $M_d$ | 响应变慢，抗冲击强 | 响应变快，敏感 | 高频振动抑制 |
| $D_d$ | 阻尼增强，无振荡 | 可能振荡 | 稳定性调节 |
| $K_d$ | 位置跟踪更紧 | 更柔顺 | 力控精度 |

### 9.4 关键公式速查

**阻抗控制力矩**：
$$
\tau = J^T(K_d \cdot e + D_d \cdot \dot{e}) + C(q,\dot{q}) + G(q)
$$

**导纳控制位置**：
$$
x_{cmd} = x_{nominal} + M_d^{-1} \int\int (F_{ext} - D_d\dot{e} - K_de) \, dt^2
$$

**频率特性**：
- 低频 ($\omega \to 0$): 刚度主导 $|Z| \approx K/\omega$
- 高频 ($\omega \to \infty$): 惯量主导 $|Z| \approx \omega M$
- 共振频率: $\omega_n = \sqrt{K/M}$

---

## 参考文献

1. Hogan, N. (1985). Impedance Control: An Approach to Manipulation. *Journal of Dynamic Systems, Measurement, and Control*.
2. Siciliano, B., & Khatib, O. (2016). *Springer Handbook of Robotics*. Springer.
3. Lynch, K. M., & Park, F. C. (2017). *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press.
