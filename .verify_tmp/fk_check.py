# FK 对照: 用运动库 DH_JXB (general_6s_new.cpp calc_forward_kin) 标准DH连乘,
# 计算候选关节向量的末端位姿, 与示教器实测 (539.053, 207.016, 230.811)mm / rx-180 ry0 rz-90 对比
import math

# 每行: alpha, a(米), d(米), theta偏移(弧度)
DH = [
    (0.0,         0.0,   0.0,    0.0),
    (-math.pi/2,  0.0,   0.0,   -math.pi/2),
    (0.0,         0.425, 0.0,    0.0),
    (0.0,         0.330, 0.191,  math.pi/2),
    (math.pi/2,   0.0,   0.164,  0.0),
    (-math.pi/2,  0.0,   0.1665, 0.0),
]

def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def dh_mat(theta, d, a, alpha):
    # 与运动库 internal_trans_matrix(q,a,alp,d) 逐项一致 (注意非标准DH写法)
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [ct,      -st,     0.0,        a],
        [st * ca,  ct * ca, -sa, -sa * d],
        [st * sa,  ct * sa,  ca,  ca * d],
        [0.0,      0.0,     0.0,      1.0],
    ]

def fk(q_deg):
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for j in range(6):
        alpha, a, d, off = DH[j]
        theta = math.radians(q_deg[j]) + off
        T = matmul(T, dh_mat(theta, d, a, alpha))
    return T

def rpy_zyx(T):
    yaw = math.degrees(math.atan2(T[1][0], T[0][0]))
    pitch = math.degrees(math.atan2(-T[2][0], math.hypot(T[2][1], T[2][2])))
    roll = math.degrees(math.atan2(T[2][1], T[2][2]))
    return yaw, pitch, roll  # yaw(Z), pitch(Y), roll(X)

PENDANT_XYZ = (539.0531600316482, 207.0162732274141, 230.81090823448963)
print("示教器实测: xyz(mm)=", [round(v, 1) for v in PENDANT_XYZ],
      " rpy_ZYX(yaw,pitch,roll)=(-90, 0, -180)  [a(rx)=-180,b(ry)=0,c(rz)=-90]")
print()
cands = {
    "A 全0 [0,0,0,0,0,0]": [0, 0, 0, 0, 0, 0],
    "B 示教器jntpos [0,0,90,0,90,0]": [0, 0, 90, 0, 90, 0],
    "C 老师home [0,0,90,0,-90,0]": [0, 0, 90, 0, -90, 0],
}
for name, q in cands.items():
    T = fk(q)
    xyz = [round(T[i][3] * 1000, 1) for i in range(3)]
    yaw, pitch, roll = rpy_zyx(T)
    err = math.sqrt(sum((xyz[i] - PENDANT_XYZ[i]) ** 2 for i in range(3)))
    print(f"{name}: xyz(mm)={xyz} yaw/pitch/roll=({yaw:.1f},{pitch:.1f},{roll:.1f}) 与示教器xyz距离={err:.1f}mm")
