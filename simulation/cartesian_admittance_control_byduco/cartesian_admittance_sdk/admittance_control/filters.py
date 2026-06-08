import numpy as np
from collections import deque

class LowPassFilter:
    """
    一阶低通滤波器 (First-Order Low Pass Filter)
    用于平滑力传感器的高频噪声。
    公式: y[n] = alpha * x[n] + (1 - alpha) * y[n-1]
    """
    def __init__(self, cutoff_freq: float, dt: float, dim: int = 6):
        """
        Args:
            cutoff_freq (float): 截止频率 (Hz)。值越小越平滑，但延迟越大。推荐 2.0 - 10.0 Hz。
            dt (float): 控制周期 (秒)。
            dim (int): 数据维度，默认为6 (Fx, Fy, Fz, Tx, Ty, Tz)。
        """
        self.dt = dt
        self.dim = dim
        # 计算滤波系数 alpha = 2*pi*dt*fc / (2*pi*dt*fc + 1)
        if cutoff_freq <= 0:
            self.alpha = 1.0 # 不滤波
        else:
            rc = 1.0 / (2 * np.pi * cutoff_freq)
            self.alpha = self.dt / (rc + self.dt)
            
        self.y_prev = np.zeros(dim)
        self.initialized = False

    def update(self, x: np.ndarray) -> np.ndarray:
        if not self.initialized:
            self.y_prev = x
            self.initialized = True
            return x
        
        y = self.alpha * x + (1 - self.alpha) * self.y_prev
        self.y_prev = y
        return y

    def reset(self):
        self.y_prev = np.zeros(self.dim)
        self.initialized = False


class WrenchProcessor:
    """
    力/力矩数据处理器
    包含：低通滤波 -> 死区处理 (Deadband) -> 偏移扣除 (Tare)
    """
    def __init__(self, filter_freq: float, dt: float, deadband: np.ndarray = None):
        """
        Args:
            filter_freq: 截止频率
            dt: 采样周期
            deadband: 死区阈值数组 (6,) [Fx, Fy, Fz, Tx, Ty, Tz]。小于此值的输入被视为0。
        """
        self.lp_filter = LowPassFilter(filter_freq, dt, dim=6)
        # 默认死区：力 1.0N, 力矩 0.1Nm。小于此值的输入将被视为 0。
        self.deadband = np.array([1.0, 1.0, 1.0, 0.1, 0.1, 0.1]) if deadband is None else deadband
        self.bias = np.zeros(6)

    def tare(self, current_wrench: np.ndarray):
        """
        传感器去皮/归零。在机器人静止且未受外力时调用。
        """
        self.bias = current_wrench.copy()
        self.lp_filter.reset()

    def process(self, raw_wrench: np.ndarray) -> np.ndarray:
        # 1. 去皮
        wrench = raw_wrench - self.bias
        
        # 2. 滤波
        filtered_wrench = self.lp_filter.update(wrench)
        
        # 3. 死区处理 (Deadband)
        # 如果值的绝对值小于死区，则置零；否则保留原值
        # 使用 np.where 保持原值，若小于死区则为0
        processed_wrench = np.where(np.abs(filtered_wrench) < self.deadband, 0.0, filtered_wrench)
        
        return processed_wrench