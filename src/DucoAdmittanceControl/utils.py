import numpy as np

def normalize_angle(angle: float) -> float:
    """
    Normalizes an angle to the range [-pi, pi].
    
    Args:
        angle: Input angle in radians.
        
    Returns:
        float: Normalized angle.
    """
    return np.arctan2(np.sin(angle), np.cos(angle))

def rvec_to_matrix(rvec: np.ndarray) -> np.ndarray:
    """
    Converts a rotation vector to a 3x3 rotation matrix using Rodrigues' formula.
    
    Args:
        rvec: 3D rotation vector.
        
    Returns:
        np.ndarray: 3x3 rotation matrix.
    """
    theta = np.linalg.norm(rvec)
    if theta < 1e-6:
        return np.eye(3)
    
    k = rvec / theta
    kx, ky, kz = k
    K = np.array([
        [0, -kz, ky],
        [kz, 0, -kx],
        [-ky, kx, 0]
    ])
    
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * np.dot(K, K)

def matrix_to_rvec(R: np.ndarray) -> np.ndarray:
    """
    Converts a 3x3 rotation matrix to a rotation vector.
    
    Args:
        R: 3x3 rotation matrix.
        
    Returns:
        np.ndarray: 3D rotation vector.
    """
    tr = np.clip(np.trace(R), -1.0, 3.0)
    theta = np.arccos((tr - 1) / 2.0)
    
    if np.abs(theta) < 1e-6:
        return np.zeros(3)
    
    # Handle singularity near 180 degrees
    # Increased threshold to 1e-2 to ensure stability near 3.14 rad
    if np.abs(theta - np.pi) < 1e-2:
        rx = np.sqrt(max(0, (R[0, 0] + 1) / 2))
        ry = np.sqrt(max(0, (R[1, 1] + 1) / 2))
        rz = np.sqrt(max(0, (R[2, 2] + 1) / 2))
        if R[0, 1] < 0: ry = -ry
        if R[0, 2] < 0: rz = -rz
        if (R[1, 2] < 0) and (ry * rz > 0): rz = -rz
        elif (R[1, 2] > 0) and (ry * rz < 0): rz = -rz
        axis = np.array([rx, ry, rz])
        return (axis / np.linalg.norm(axis)) * theta
        
    factor = theta / (2 * np.sin(theta))
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * factor

def get_orientation_error(ref_rvec: np.ndarray, curr_rvec: np.ndarray) -> np.ndarray:
    """
    Calculates the orientation error vector (Base Frame) representing deviation OF Curr FROM Ref.
    Mathematically: R_err = R_curr * R_ref^T. 
    This corresponds to "Current - Reference" in linear terms.
    
    Args:
        ref_rvec: Reference orientation vector.
        curr_rvec: Current orientation vector.
        
    Returns:
        np.ndarray: Error rotation vector in Base Frame.
    """
    R_ref = rvec_to_matrix(ref_rvec)
    R_curr = rvec_to_matrix(curr_rvec)
    # Calculate "Displacement" from Ref to Curr
    # R_diff * R_ref = R_curr  =>  R_diff = R_curr * R_ref^T
    R_diff = np.dot(R_curr, R_ref.T) 
    return matrix_to_rvec(R_diff)