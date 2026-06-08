# Cartesian Admittance Control SDK

这是一个为工业机械臂设计的笛卡尔空间导纳控制（Admittance Control）SDK。它允许机器人通过末端六维力/力矩传感器（F/T Sensor）实现柔顺交互、拖动示教或恒力控制。

## 功能特性

*   **核心控制**: 实现了经典的 $M \ddot{x} + D \dot{x} + K x = F_{ext}$ 导纳控制律。
*   **信号处理**: 内置低通滤波器（Low-pass Filter）、死区处理（Deadband）和去皮（Tare）功能，有效处理传感器噪声。
*   **数学工具**: 封装了旋转矩阵与旋转向量的转换，确保数值稳定性。
*   **非侵入式**: 纯 Python 实现，输入为传感器数据和标称位姿，输出为修正后的位姿，通过标准的 Cartesian Servo 接口发送给机器人。

## 安装

```bash
cd cartesian_admittance_sdk
pip install .
```

## 快速上手

### 1. 初始化

在使用前，你需要根据机器人的特性调整 **M (质量)**, **D (阻尼)**, **K (刚度)** 参数。

```python
import numpy as np
from admittance_control import AdmittanceController, WrenchProcessor

# 控制周期 (例如 2ms)
dt = 0.002 

# 1. 配置导纳参数
# M: 虚拟惯量。值越大，机器人感觉越"重"，抵抗加速度变化的能力越强。
M = np.array([5.0, 5.0, 5.0, 1.0, 1.0, 1.0]) 

# K: 虚拟刚度。值越大，机器人越"硬"，抵抗位移的能力越强 (回到原位的力越大)。
# 如果要做"零力拖动" (Free Drive)，将 K 设为 0。
K = np.array([100.0, 100.0, 100.0, 50.0, 50.0, 50.0])

# D: 虚拟阻尼。防止震荡，耗散能量。通常需要根据 sqrt(K/M) 来调整临界阻尼。
D = np.array([40.0, 40.0, 40.0, 5.0, 5.0, 5.0])

controller = AdmittanceController(M, D, K, dt)

# 2. 配置传感器处理器
# 截止频率 5Hz，力死区 2N，力矩死区 0.2Nm
processor = WrenchProcessor(filter_freq=5.0, dt=dt, 
                            deadband=np.array([2.0, 2.0, 2.0, 0.2, 0.2, 0.2]))
```

### 2. 控制循环

这是一个伪代码示例，展示如何在机器人的实时控制线程中使用。

```python
# 假设 robot 是你的机器人接口对象
current_pose = robot.get_current_pose() # [x, y, z, R...]
sensor_data = robot.get_ft_sensor_data() # [Fx, Fy, Fz, Tx, Ty, Tz]

# 第一步：传感器去皮 (在机器人静止且未受外力时执行一次)
processor.tare(sensor_data)

while robot.is_running():
    # 1. 获取最新数据
    raw_wrench = robot.get_ft_sensor_data()
    nominal_pos = robot.get_planned_target_pos() # 这一刻机器人"应该"在的位置
    nominal_ori = robot.get_planned_target_ori() # 旋转矩阵 (3x3)
    
    # 重要：将传感器数据转换到基座坐标系 (Base Frame)
    # 传感器通常在法兰坐标系 (Sensor Frame) 下读取数据
    # F_base = R_base_sensor * F_sensor
    R_current = robot.get_current_rotation_matrix()
    wrench_base = np.zeros(6)
    wrench_base[:3] = R_current @ raw_wrench[:3] # 力转换
    wrench_base[3:] = R_current @ raw_wrench[3:] # 力矩转换
    
    # 2. 信号处理 (滤波 + 死区)
    clean_wrench = processor.process(wrench_base)
    
    # 3. 导纳计算
    # compliant_pos/ori 是计算出的"柔顺位姿"
    comp_pos, comp_ori, _ = controller.update(nominal_pos, nominal_ori, clean_wrench)
    
    # 4. 发送给机器人
    # 使用机器人的 Cartesian Servo / Jog 接口
    robot.servo_cartesian(comp_pos, comp_ori)
    
    # 维持控制频率
    time.sleep(dt)
```

## 关键注意事项

1.  **坐标系转换 (CRITICAL)**:
    *   `AdmittanceController` 假设所有的输入（位置、力）都在同一个坐标系下（通常是 **基座坐标系 Base Frame**）。
    *   **力传感器读数**通常是在 **传感器坐标系** 或 **工具坐标系** 下的。
    *   **必须**先将力数据转换到基座坐标系：$F_{base} = R_{base\_tool} \cdot F_{tool}$。如果不这样做，推拉机器人时它的反应方向会乱掉。

2.  **重力补偿**:
    *   如果传感器安装在末端，它会测出末端负载（夹爪+工件）的重力。
    *   本 SDK 提供了基础的 `.tare()` (去皮) 功能，适用于负载姿态变化不大的场景。
    *   对于负载姿态大幅变化的场景，需要根据当前的 $R$ 实时计算重力分量并扣除：$F_{net} = F_{raw} - R^T \cdot G_{load}$。

3.  **安全限幅**:
    *   建议在将 `comp_pos` 发送给机器人前，检查其与 `nominal_pos` 的偏差距离。如果偏差过大（例如 > 5cm），应触发急停，防止飞车。

## 参数整定指南

*   **感觉太硬/推不动**: 减小 **K**，减小 **D**。
*   **感觉太软/回弹慢**: 增大 **K**。
*   **发生震荡/抖动**: 增大 **D** (阻尼)，或者增大 **M** (惯量)。
*   **反应迟钝**: 增大传感器滤波的截止频率（允许更多高频信号），或减小 **M**。
