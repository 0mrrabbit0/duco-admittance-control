import numpy as np

class LowPassFilter:
    """
    First-order Low Pass Filter (Exponential Moving Average).
    """
    def __init__(self, alpha: float = 0.1, dim: int = 6):
        """
        Args:
            alpha: Smoothing factor in [0, 1]. 0.0=Static, 1.0=Passthrough.
            dim: Dimension of the data vector.
        """
        self.alpha = np.clip(alpha, 0.0, 1.0)
        self.dim = dim
        self.y = np.zeros(dim)
        self.initialized = False

    def update(self, x: np.ndarray) -> np.ndarray:
        """
        Updates the filter with a new measurement.

        Args:
            x: Input vector.

        Returns:
            np.ndarray: Filtered vector.
        """
        x = np.array(x, dtype=np.float64)
        
        if not self.initialized:
            self.y = x
            self.initialized = True
            return self.y
        
        self.y = (1.0 - self.alpha) * self.y + self.alpha * x
        return self.y

    def reset(self):
        """Resets the filter state."""
        self.y = np.zeros(self.dim)
        self.initialized = False