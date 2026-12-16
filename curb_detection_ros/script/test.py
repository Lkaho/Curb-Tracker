import numpy as np

def transfer():
    A = np.array([
        [0.0199013,-0.999782,-0.00631218,0.264619],
        [0.0238781,0.00678706,-0.999691,0.00439738],
        [0.999517,0.0197444,0.024008,-0.0861589],
        [0,0,0,1]
    ])

   
    B = np.array([
        [0.00152404,-0.999943,-0.0105859,-0.0778083],
        [-0.000520235,0.0105853,-0.999944,0.0100482],
        [0.999999,0.00152933,-0.000504006,-0.57558],
        [0,0,0,1]
    ])

    
    B_inv = np.linalg.inv(B)

    C = np.dot(B_inv, A)

    print("变换矩阵 C 是：")
    print(C)


def quaternion_to_rotation_matrix(q):
    """将四元数转换为旋转矩阵。
    参数:
        q: 四元数 [qw, qx, qy, qz]
    返回:
        3x3 旋转矩阵
    """
    qw, qx, qy, qz = q
    R = np.array([
        [1 - 2*qy**2 - 2*qz**2, 2*qx*qy - 2*qz*qw, 2*qx*qz + 2*qy*qw],
        [2*qx*qy + 2*qz*qw, 1 - 2*qx**2 - 2*qz**2, 2*qy*qz - 2*qx*qw],
        [2*qx*qz - 2*qy*qw, 2*qy*qz + 2*qx*qw, 1 - 2*qx**2 - 2*qy**2]
    ])
    return R

def transformation_matrix_from_quaternion_and_translation(q, t):
    """根据四元数和平移向量计算4x4变换矩阵。
    参数:
        q: 四元数 [qw, qx, qy, qz]
        t: 平移向量 [tx, ty, tz]
    返回:
        4x4 变换矩阵
    """
    R = quaternion_to_rotation_matrix(q)
    T = np.array(t).reshape(3, 1)
    M = np.block([
        [R, T],
        [0, 0, 0, 1]
    ])
    print("变换矩阵 M 是：" ) 
    print(M)


if __name__ == "__main__":
    transfer()
    q = [0.99979725, -0.00791891, 0.01839065, -0.00212801]
    t = [-0.21723255,  0.01970878, -0.01343857] 
    transformation_matrix_from_quaternion_and_translation(q, t)
