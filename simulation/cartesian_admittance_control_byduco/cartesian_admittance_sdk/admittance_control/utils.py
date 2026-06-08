import numpy as np
import math

def rotation_matrix_to_axis_angle(R):
    """
    将旋转矩阵转换为轴角向量 (Rotation Vector)
    Returns: vector v, where direction is axis and norm is angle.
    """
    # 保证 R 是正交矩阵
    U, _, Vt = np.linalg.svd(R)
    R_ortho = U @ Vt
    
    angle = np.arccos(np.clip((np.trace(R_ortho) - 1) / 2, -1.0, 1.0))
    
    if np.isclose(angle, 0.0):
        return np.zeros(3)
        
    rx = R_ortho[2, 1] - R_ortho[1, 2]
    ry = R_ortho[0, 2] - R_ortho[2, 0]
    rz = R_ortho[1, 0] - R_ortho[0, 1]
    
    axis = np.array([rx, ry, rz])
    norm = np.linalg.norm(axis)
    if norm < 1e-6:
        return np.zeros(3)
        
    axis = axis / norm
    return axis * angle

def axis_angle_to_rotation_matrix(v):
    """
    Rodrigues' formula: 将旋转向量转换为旋转矩阵
    """
    theta = np.linalg.norm(v)
    if theta < 1e-6:
        return np.eye(3)
        
    k = v / theta
    K = np.array([
        [0, -k[2], k[1]],
        [k[2], 0, -k[0]],
        [-k[1], k[0], 0]
    ])
    
    R = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * (K @ K)
    return R

def integrate_rotation(R_current, angular_velocity_vector, dt):
    """
    对旋转矩阵进行数值积分
    R_next = R_delta * R_current (Local Frame Integration)
    Or R_next = R_current * R_delta (Global Frame Integration)
    
    Admittance control usually assumes perturbations in the End-Effector frame.
    If 'angular_velocity_vector' is in Global Frame: R_next = Exp(w * dt) * R_current
    If 'angular_velocity_vector' is in Local Frame:  R_next = R_current * Exp(w * dt)
    
    Standard Admittance Law calculates acceleration in Global/Base Frame usually.
    We assume Global Frame here.
    """
    delta_rot_vec = angular_velocity_vector * dt
    R_delta = axis_angle_to_rotation_matrix(delta_rot_vec)
    return R_delta @ R_current