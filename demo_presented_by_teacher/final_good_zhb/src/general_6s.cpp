#include "./inc/general_6s.h"
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

// 确保 PI 定义
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace std;
using namespace Eigen;

General_6S *g_general_6s = nullptr;

// ==================================================================================
//  [内部静态函数] 移植自 tools_manager_all_in_one_ytf.cpp 的核心算法
//  使用 static 修饰，仅在本文件内部可见，无需修改 header 文件
// ==================================================================================

// 辅助函数：计算单个关节的变换矩阵 (对应原 trans 函数)
void General_6S::five_move_joint_interp(const VectorXd &posOrigin, const VectorXd &velOrigin, const VectorXd &accOrigin, const VectorXd &posTarget, const VectorXd &velTarget, const VectorXd &accTarget, double Ts, double time, int dim, std::deque<double> &deque) {}

static MatrixXd internal_trans_matrix(double q, double a, double alp, double d)
{
    MatrixXd T(4, 4);
    T(0, 0) = cos(q);
    T(0, 1) = -sin(q);
    T(0, 2) = 0;
    T(0, 3) = a;
    T(1, 0) = sin(q) * cos(alp);
    T(1, 1) = cos(q) * cos(alp);
    T(1, 2) = -sin(alp);
    T(1, 3) = -sin(alp) * d;
    T(2, 0) = sin(q) * sin(alp);
    T(2, 1) = cos(q) * sin(alp);
    T(2, 2) = cos(alp);
    T(2, 3) = cos(alp) * d;
    T(3, 0) = 0;
    T(3, 1) = 0;
    T(3, 2) = 0;
    T(3, 3) = 1;
    return T;
}

// ---------- 小工具：把角度归一化到 [0, 2pi) ----------
static double wrap_0_2pi(double a)
{
    const double TWO_PI = 2.0 * M_PI;
    a = std::fmod(a, TWO_PI);
    if (a < 0)
        a += TWO_PI;
    return a;
}

// ---------- 小工具：判断“从0沿CCW走到endAngle(>0)时，midAngle是否在路径上” ----------
static bool mid_on_ccw_path(double midAngle, double endAngle)
{
    // 假设起点角度为0，CCW路径长度=endAngle(已在[0,2pi))
    // mid在路径上 <=> midAngle in [0, endAngle]
    return midAngle <= endAngle + 1e-12;
}

// ---- 小工具：rpy(roll,pitch,yaw) -> Quaternion ----
// 如果你项目的 rpy 顺序不是 ZYX( yaw-pitch-roll )，按你的实际顺序改这里！
static Eigen::Quaterniond rpy_to_quat(double r, double p, double y)
{
    Eigen::AngleAxisd Rx(r, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd Ry(p, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rz(y, Eigen::Vector3d::UnitZ());
    // 常见：R = Rz * Ry * Rx  (yaw-pitch-roll)
    Eigen::Matrix3d R = (Rz * Ry * Rx).toRotationMatrix();
    return Eigen::Quaterniond(R);
}

// ---- 小工具：Quaternion -> rpy(roll,pitch,yaw) ----
// 同理：如果你项目 rpy 定义不同，改这里
static Eigen::Vector3d quat_to_rpy(const Eigen::Quaterniond &q)
{
    Eigen::Matrix3d R = q.toRotationMatrix();

    // yaw(Z), pitch(Y), roll(X) : ZYX
    double yaw = std::atan2(R(1, 0), R(0, 0));
    double pitch = std::atan2(-R(2, 0), std::sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));
    double roll = std::atan2(R(2, 1), R(2, 2));

    return Eigen::Vector3d(roll, pitch, yaw);
}

// ---- 小工具：三点定圆，返回圆心、法向、半径、起止角 ----
static bool build_circle_from_3pts(const Eigen::Vector3d &p0,
                                   const Eigen::Vector3d &p1,
                                   const Eigen::Vector3d &p2,
                                   Eigen::Vector3d &center,
                                   Eigen::Vector3d &normal,
                                   double &radius,
                                   Eigen::Vector3d &u, Eigen::Vector3d &v,
                                   double &theta0, double &theta2)
{
    const double EPS = 1e-9;

    Eigen::Vector3d a = p1 - p0;
    Eigen::Vector3d b = p2 - p0;
    normal = a.cross(b);
    double n_norm = normal.norm();
    if (n_norm < EPS)
        return false; // 三点共线/近共线
    normal /= n_norm;

    // 计算圆心：在平面内求两条垂直平分线交点
    Eigen::Vector3d a_mid = (p0 + p1) * 0.5;
    Eigen::Vector3d b_mid = (p0 + p2) * 0.5;

    Eigen::Vector3d a_perp = normal.cross(a);
    Eigen::Vector3d b_perp = normal.cross(b);

    // 解：a_mid + s*a_perp = b_mid + t*b_perp
    Eigen::Matrix<double, 3, 2> M;
    M.col(0) = a_perp;
    M.col(1) = -b_perp;
    Eigen::Vector3d rhs = b_mid - a_mid;

    // 最小二乘
    Eigen::Vector2d st = (M.transpose() * M).ldlt().solve(M.transpose() * rhs);
    center = a_mid + st(0) * a_perp;

    radius = (p0 - center).norm();
    if (radius < EPS)
        return false;

    // 在圆平面上建立正交基 u,v
    u = (p0 - center).normalized();
    v = normal.cross(u).normalized();

    auto angle_of = [&](const Eigen::Vector3d &p) -> double
    {
        Eigen::Vector3d d = (p - center);
        double x = d.dot(u);
        double y = d.dot(v);
        return std::atan2(y, x);
    };

    theta0 = angle_of(p0);
    double theta1 = angle_of(p1);
    theta2 = angle_of(p2);

    // 选择从 theta0 到 theta2 的方向，使得能经过 p1（用角度包含判断）
    auto wrap = [](double t)
    {
        while (t <= -M_PI)
            t += 2 * M_PI;
        while (t > M_PI)
            t -= 2 * M_PI;
        return t;
    };

    double d02 = wrap(theta2 - theta0);
    double d01 = wrap(theta1 - theta0);

    // 判断 p1 是否在 theta0->theta2 的插值弧段上；若不在，反向走
    auto on_arc = [&](double d_target) -> bool
    {
        // d_target 与 d02 同向且幅值不超过
        if (d02 >= 0)
            return (d_target >= 0 && d_target <= d02);
        else
            return (d_target <= 0 && d_target >= d02);
    };

    if (!on_arc(d01))
    {
        // 反向：换另一条弧，相当于让 d02 走 2pi - d02
        if (d02 >= 0)
            d02 = d02 - 2 * M_PI;
        else
            d02 = d02 + 2 * M_PI;
        theta2 = theta0 + d02;
    }
    else
    {
        theta2 = theta0 + d02;
    }

    return true;
}

// 核心逆解算法 (对应原 CRinversekine 函数)
// 输入: [x, y, z, gamma, beta, alpha] (弧度)
// 输出: 8x6 矩阵，每行一组解 (弧度)
static MatrixXd internal_solve_ik(Eigen::VectorXd Pos)
{
    MatrixXd AllSloverTheta = MatrixXd::Zero(8, 6);

    // 1. 定义 DH 参数 (从 tools 文件移植，激活的是 "夹水瓶 0.22" 那一组)
    MatrixXd DH_JXB(6, 4);
    DH_JXB << 0, 0, 0, 0, // alpha, a, d, theta.offset
        -M_PI / 2, 0, 0, -M_PI / 2,
        0, 0.425, 0, 0,
        0, 0.330, 0.191, M_PI / 2,
        M_PI / 2, 0, 0.164, 0,
        -M_PI / 2, 0, 0.1665, 0;

    double p2 = DH_JXB(1, 3);
    double p4 = DH_JXB(3, 3);
    double a2 = DH_JXB(2, 1);
    double a3 = DH_JXB(3, 1);
    double d1 = 0;
    double d4 = DH_JXB(3, 2);
    double d5 = DH_JXB(4, 2);
    double X = Pos(0);
    double Y = Pos(1);
    double Z = Pos(2);
    double gama = Pos(3); // rpy中r是绕世界坐标系z轴，p是y，y是x.依次对应伽马，贝塔，阿尔法
    double beta = Pos(4);
    double alpha = Pos(5);

    double theta7 = 0;
    double a6 = 0;
    double afa6 = 0;
    double d7 = DH_JXB(5, 2); // a和alp是6 d是7

    Eigen::Matrix4d T67;
    T67 << cos(theta7), -sin(theta7), 0, a6,
        sin(theta7) * cos(afa6), cos(theta7) * cos(afa6), -sin(afa6), -sin(afa6) * d7,
        sin(theta7) * sin(afa6), cos(theta7) * sin(afa6), cos(afa6), cos(afa6) * d7,
        0, 0, 0, 1;

    Eigen::Matrix4d T_goat = Matrix4d::Identity();
    Matrix3d rot = (AngleAxisd(gama, Vector3d::UnitZ()) * AngleAxisd(beta, Vector3d::UnitY()) * AngleAxisd(alpha, Vector3d::UnitX())).toRotationMatrix();
    T_goat.block<3, 3>(0, 0) = rot;
    T_goat.block<3, 1>(0, 3) = Vector3d(X, Y, Z);
    Eigen::Matrix4d T06 = T_goat * T67.inverse();
    double nx = T06(0, 0), ny = T06(1, 0);
    double ox = T06(0, 1), oy = T06(1, 1);
    double ax = T06(0, 2), ay = T06(1, 2), az = T06(2, 2);
    double px = T06(0, 3), py = T06(1, 3), pz = T06(2, 3);
    int k = 0;

    double ForJudgment = px * px + py * py - d4 * d4;

    if (ForJudgment < 1e-6)
    {
        cout << "Out of workspace Unable to solve" << endl;
    }
    else
    {
        if (ForJudgment >= -1e-6 && ForJudgment < 0)
        {
            ForJudgment = 0;
        }
        double theta1_1 = atan2(py, px) - atan2(d4, sqrt(ForJudgment));
        double theta1_2 = atan2(py, px) - atan2(d4, -sqrt(ForJudgment));

        vector<double> S5(4);
        vector<double> theta5(4);
        S5[0] = sqrt(pow(-sin(theta1_1) * nx + cos(theta1_1) * ny, 2) + pow(-sin(theta1_1) * ox + cos(theta1_1) * oy, 2));
        theta5[0] = atan2(S5[0], -sin(theta1_1) * ax + cos(theta1_1) * ay);
        S5[1] = -S5[0];
        theta5[1] = atan2(S5[1], -sin(theta1_1) * ax + cos(theta1_1) * ay);
        S5[2] = sqrt(pow(-sin(theta1_2) * nx + cos(theta1_2) * ny, 2) + pow(-sin(theta1_2) * ox + cos(theta1_2) * oy, 2));
        theta5[2] = atan2(S5[2], -sin(theta1_2) * ax + cos(theta1_2) * ay);
        S5[3] = -S5[2];
        theta5[3] = atan2(S5[3], -sin(theta1_2) * ax + cos(theta1_2) * ay);

        vector<double> S234(4), C234(4), B1(4), B2(4), theta234(4);
        vector<double> A(4), B(4), C(4), theta2(8), theta23(8), theta3(8), theta4(8);

        for (int i = 0; i < 4; i++)
        {
            if (abs(S5[i]) > 1e-6)
            {
                double theta6 = atan2((sin(i < 2 ? theta1_1 : theta1_2) * ox - cos(i < 2 ? theta1_1 : theta1_2) * oy) / S5[i], (-sin(i < 2 ? theta1_1 : theta1_2) * nx + cos(i < 2 ? theta1_1 : theta1_2) * ny) / S5[i]);
                S234[i] = az / S5[i];
                C234[i] = -(cos(i < 2 ? theta1_1 : theta1_2) * ax + sin(i < 2 ? theta1_1 : theta1_2) * ay) / S5[i];
                theta234[i] = atan2(S234[i], C234[i]);
                B1[i] = cos(i < 2 ? theta1_1 : theta1_2) * px + sin(i < 2 ? theta1_1 : theta1_2) * py - d5 * S234[i];
                B2[i] = d5 * C234[i] - pz;
                A[i] = -2 * B2[i] * a2;
                B[i] = 2 * B1[i] * a2;
                C[i] = B1[i] * B1[i] + B2[i] * B2[i] + a2 * a2 - a3 * a3;

                if (A[i] * A[i] + B[i] * B[i] - C[i] * C[i] >= 0)
                {
                    theta2[i * 2] = atan2(B[i], A[i]) - atan2(C[i], sqrt(A[i] * A[i] + B[i] * B[i] - C[i] * C[i]));
                    theta2[i * 2 + 1] = atan2(B[i], A[i]) - atan2(C[i], -sqrt(A[i] * A[i] + B[i] * B[i] - C[i] * C[i]));
                    theta23[i * 2] = atan2((B2[i] - a2 * sin(theta2[i * 2])) / a3, (B1[i] - a2 * cos(theta2[i * 2])) / a3);
                    theta23[i * 2 + 1] = atan2((B2[i] - a2 * sin(theta2[i * 2 + 1])) / a3, (B1[i] - a2 * cos(theta2[i * 2 + 1])) / a3);
                    theta4[i * 2] = theta234[i] - theta23[i * 2];
                    theta4[i * 2 + 1] = theta234[i] - theta23[i * 2 + 1];
                    theta3[i * 2] = theta23[i * 2] - theta2[i * 2];
                    theta3[i * 2 + 1] = theta23[i * 2 + 1] - theta2[i * 2 + 1];

                    AllSloverTheta.row(k) << (i < 2 ? theta1_1 : theta1_2), theta2[i * 2] - p2, theta3[i * 2], theta4[i * 2] - p4, theta5[i], theta6;
                    k++;
                    AllSloverTheta.row(k) << (i < 2 ? theta1_1 : theta1_2), theta2[i * 2 + 1] - p2, theta3[i * 2 + 1], theta4[i * 2 + 1] - p4, theta5[i], theta6;
                    k++;
                }
            }
        }

        if (k > 0)
        {
            for (int i = 0; i < k; ++i)
            {
                for (int j = 0; j < 6; ++j)
                {
                    if (AllSloverTheta(i, j) <= -M_PI)
                        AllSloverTheta(i, j) += 2 * M_PI;
                    else if (AllSloverTheta(i, j) >= M_PI)
                        AllSloverTheta(i, j) -= 2 * M_PI;
                }
            }
        }
        else
        {
            cout << "Singular position Unable to solve" << endl;
        }
    }

    return AllSloverTheta;
}

// ==================================================================================
//  General_6S 类成员实现 (接口与头文件保持一致)
// ==================================================================================

VectorXd General_6S::tr_2_MCS(MatrixXd m) // 转移矩阵转直角坐标
{
    VectorXd posMCS(6);
    posMCS << m.block(0, 3, 3, 1), tr_2_rpy(m);
    return posMCS;
}

// ---------------------------------------------------------
// 替换后的正向运动学 (调用内部静态函数)
// ---------------------------------------------------------
void General_6S::calc_forward_kin(const VectorXd &posACS, MatrixXd &transMatrix)
{
    VectorXd q(6);
    // 此处正解部分需要自己写
    VectorXd q_rad = posACS * M_PI / 180.0;

    // 使用 DH_JXB 参数（从 general_6s-new.cpp 中复制）
    MatrixXd DH_JXB(6, 4);
    DH_JXB << 0, 0, 0, 0, // alpha, a, d, theta.offset
        -M_PI / 2, 0, 0, -M_PI / 2,
        0, 0.425, 0, 0,
        0, 0.330, 0.191, M_PI / 2,
        M_PI / 2, 0, 0.164, 0,
        -M_PI / 2, 0, 0.1665, 0;

    // 计算每个关节的变换矩阵
    Matrix4d T = Matrix4d::Identity();

    for (int i = 0; i < 6; i++)
    {
        double alpha = DH_JXB(i, 0);
        double a = DH_JXB(i, 1);
        double d = DH_JXB(i, 2);
        double theta_offset = DH_JXB(i, 3);
        double theta = theta_offset + q_rad[i];

        Matrix4d Ti;
        Ti = internal_trans_matrix(theta, a, alpha, d);

        T = T * Ti;
    }

    transMatrix = T;
}

// ---------------------------------------------------------
void General_6S::calc_inverse_kin(const MatrixXd &transMatrix, const VectorXd &posLast, VectorXd &posACS)
{
    if (transMatrix.rows() != 4 || transMatrix.cols() != 4 || posLast.size() != 6 || posACS.size() != 6)
    {
        return;
    }

    // 1. 提取 XYZ 和 RPY (作为 CRinversekine 的输入)
    double x = transMatrix(0, 3);
    double y = transMatrix(1, 3);
    double z = transMatrix(2, 3);

    // 计算欧拉角 (ZYX顺序对应 Gamma, Beta, Alpha)
    double gamma = atan2(transMatrix(1, 0), transMatrix(0, 0));
    double beta = atan2(-transMatrix(2, 0), sqrt(pow(transMatrix(2, 1), 2) + pow(transMatrix(2, 2), 2)));
    double alpha = atan2(transMatrix(2, 1), transMatrix(2, 2));

    VectorXd arm_goal_input(6);
    arm_goal_input << x, y, z, gamma, beta, alpha;

    // 2. 调用移植过来的解析解算法
    MatrixXd AllSloverTheta = internal_solve_ik(arm_goal_input);

    // 3. 选解策略 (完全复刻 tools 中的 jointStateCallback 逻辑)
    // 必须包含特定的安全约束和权重，否则容易选错解
    VectorXd last_rad = posLast * M_PI / 180.0;
    double min_distance = std::numeric_limits<double>::max();
    int best_solution_index = -1;

    vector<pair<double, double>> joint_limits = {
        {-360, 360}, // 关节1：±360度
        {-360, 360}, // 关节2：±360度
        {-360, 360}, // 关节3：±360度
        {-360, 360}, // 关节4：±360度
        {-360, 360}, // 关节5：±360度
        {-360, 360}  // 关节6：±360度
    };

    // 准备上一时刻的角度 (转弧度)

    for (int i = 0; i < 8; i++)
    {
        // 检查是否为有效解（非全零）
        if (AllSloverTheta.row(i).norm() < 1e-6)
        {
            continue;
        }

        // 检查关节限位
        bool within_limits = true;
        for (int j = 0; j < 6; j++)
        {
            double angle_rad = AllSloverTheta(i, j);
            double angle_deg = angle_rad / M_PI * 180;

            // 归一化到[-180, 180]度
            while (angle_deg > 180)
                angle_deg -= 360;
            while (angle_deg < -180)
                angle_deg += 360;

            // 检查是否在限位范围内
            if (angle_deg < joint_limits[j].first || angle_deg > joint_limits[j].second)
            {
                within_limits = false;
                break;
            }
        }

        if (!within_limits)
        {
            continue;
        }

        // 计算与上一时刻的欧氏距离（考虑角度的周期性）
        double distance = 0;
        for (int j = 0; j < 6; j++)
        {
            // 考虑关节角度的周期性（相差2π的等价性）
            double diff = fmod(abs(AllSloverTheta(i, j) - last_rad[j]), 2 * M_PI);
            if (diff > M_PI)
            {
                diff = 2 * M_PI - diff;
            }
            distance += diff * diff;
        }

        // 添加权重：优先选择关节1、4、5、6变动小的解
        double weighted_distance = distance;
        weighted_distance += 0.5 * fmod(abs(AllSloverTheta(i, 0) - last_rad[0]), 2 * M_PI); // 关节1权重
        weighted_distance += 0.3 * fmod(abs(AllSloverTheta(i, 3) - last_rad[3]), 2 * M_PI); // 关节4权重
        weighted_distance += 0.3 * fmod(abs(AllSloverTheta(i, 4) - last_rad[4]), 2 * M_PI); // 关节5权重
        weighted_distance += 0.3 * fmod(abs(AllSloverTheta(i, 5) - last_rad[5]), 2 * M_PI); // 关节6权重

        if (weighted_distance < min_distance)
        {
            min_distance = weighted_distance;
            best_solution_index = i;
        }
    }

    // 跳过无效行 (全0行)

    // 这里的逻辑是优先考虑 1, 4, 5, 6 轴的变动最小化，且极度不希望 1 轴大幅转动

    // 4. 如果找不到满足约束的解，执行保底策略 (找最近的，忽略约束)
    if (best_solution_index != -1)
    {
        for (int j = 0; j < 6; j++)
        {
            posACS[j] = rad2deg(AllSloverTheta(best_solution_index, j));
        }
    }
    else
    {
        // 如果没有找到有效解，尝试保底策略：找最近的解（忽略限位）
        min_distance = std::numeric_limits<double>::max();
        best_solution_index = -1;

        for (int i = 0; i < 8; i++)
        {
            if (AllSloverTheta.row(i).norm() < 1e-6)
            {
                continue;
            }

            double distance = 0;
            for (int j = 0; j < 6; j++)
            {
                double diff = fmod(abs(AllSloverTheta(i, j) - last_rad[j]), 2 * M_PI);
                if (diff > M_PI)
                {
                    diff = 2 * M_PI - diff;
                }
                distance += diff * diff;
            }

            if (distance < min_distance)
            {
                min_distance = distance;
                best_solution_index = i;
            }
        }

        if (best_solution_index != -1)
        {
            for (int j = 0; j < 6; j++)
            {
                posACS[j] = (AllSloverTheta(best_solution_index, j)) / M_PI * 180.00;
            }
        }
        else
        {
            // 实在无解，保持上一时刻位置
            posACS = posLast;
        }
    }
    // 5. 将结果转回角度制
    for (int j = 0; j < 6; j++)
    {
        while (posACS[j] > 180)
            posACS[j] -= 360;
        while (posACS[j] < -180)
            posACS[j] += 360;
    }
}

void General_6S::move_joint_interp(const VectorXd &targetPoint,
                                   const VectorXd &originPoint, const VectorXd &velCurrent, const VectorXd &accCurrent, double Ts, double velPerc,
                                   double accPerc, double decPerc, double jerkPerc, std::deque<double> &deque)
{
    int n = 6;
    VectorXd posacs(n);
    int mcsDimension = 6;
    VectorXd posmcs(mcsDimension);

    VectorXd posOrigin(originPoint);
    VectorXd posTarget(targetPoint);

    VectorXd posOffset(n);
    posOffset = posTarget - posOrigin;

    VectorXd t(n);
    double T = 0;
    VectorXd tA(n);
    double tAcc = 0;
    VectorXd tD(n);
    double tDec = 0;

_AdjustVel:

    velPerc = velPerc / 100;
    accPerc = accPerc / 100;
    decPerc = decPerc / 100;

    // 第一步：确定加（减）速段时间tAcc
    for (int ai = 0; ai != n; ++ai)
    {
        tA[ai] = fabs((velPerc * 1.0 * (motor_param.RatedVel[ai]) * sgn_Positive(posOffset[ai]) - velCurrent[ai]) / (accPerc * (motor_param.maxAcc[ai]) * (motor_param.RatedVel[ai])));
        tD[ai] = (velPerc * 1.0) / (decPerc * fabs(motor_param.maxDecel[ai]));

        if (tA[ai] > (velPerc * 1.0) / (accPerc * fabs(motor_param.maxAcc[ai])))
        {
            tA[ai] = (velPerc * 1.0) / (accPerc * fabs(motor_param.maxAcc[ai]));
        }
    }

    tAcc = tA[0];
    tDec = tD[0];
    for (int ai = 1; ai != n; ++ai)
    {
        if ((tAcc > tA[ai] || tAcc < 2 * Ts) && (fabs(posOffset[ai]) > 0.1) && tA[ai] > Ts)
        {
            tAcc = tA[ai];
        }
        if (tDec > tD[ai] && (fabs(posOffset[ai]) > 0.1))
        {
            tDec = tD[ai];
        }
    }

    for (int ai = 0; ai != n; ++ai)
    {
        if ((tAcc < tA[ai]) && (fabs(posOffset[ai]) > 0.1))
        {
            tAcc = tA[ai];
        }

        if ((tDec < tD[ai]) && (fabs(posOffset[ai]) > 0.1))
        {
            tDec = tD[ai];
        }
    }
    if (!tAcc || !tDec)
    {
        return;
    }

    // 第二步：若全程视作匀速运动，确定各轴最大运动时间T

    for (int ai = 0; ai < n; ++ai)
    {
        if (velPerc > 0.998 && (motor_param.maxRotSpeed[ai] < 1.05))
        {
            t[ai] = fabs(posOffset[ai] - tA[ai] / 2 * velCurrent[ai]) / (velPerc * (motor_param.RatedVel[ai]) * 0.998);
        }
        else
        {
            t[ai] = fabs(posOffset[ai] - tA[ai] / 2 * velCurrent[ai]) / (velPerc * (motor_param.RatedVel[ai]));
        }
    }
    // 比较时间大小，取最大值赋值给T
    T = t[0];
    for (int ai = 1; ai != n; ++ai)
    {
        if (T < t[ai])
        {
            T = t[ai];
        }
    }
    if (!T)
    {
        return;
    }

    // 第三步：确定匀速段时间tConst
    double tf = T + tAcc / 2 + tDec / 2;
    double tConst = tf - tAcc - tDec;
    if (tConst < 0)
    {
        velPerc = velPerc * 98;
        accPerc = accPerc * 98;
        decPerc = decPerc * 98;
        goto _AdjustVel;
    }

    // 第四步：确定加速段、匀速段、减速段的插补步数（N1,N2,N3），并确定最终的运行时间
    size_t N1 = static_cast<size_t>(tAcc / Ts);
    size_t N2 = static_cast<size_t>(tConst / Ts);
    size_t N3 = static_cast<size_t>(tDec / Ts);
    if (N1 == 0)
    {
        N1 = 1;
    }
    tAcc = N1 * Ts;
    tConst = N2 * Ts;
    tDec = N3 * Ts;
    T = tConst + tAcc / 2 + tDec / 2;

    // 第五步：计算各轴最终运行时的平均速度
    VectorXd velConst(n);
    for (int ai = 0; ai != n; ++ai)
    {
        velConst[ai] = (posOffset[ai] - tAcc / 2 * velCurrent[ai]) / T;
    }

    // 第六步：轨迹插补
    VectorXd posInterp(n);
    VectorXd pLast(n);

    pLast = deg2rad(originPoint);

    //(1)加速段
    VectorXd accPosEnd(n);
    std::deque<Quintic_Coe> coeQuintic(n);

    for (int ai = 0; ai != n; ++ai)
    {
        accPosEnd[ai] = posOrigin[ai] + (velConst[ai] + velCurrent[ai]) * tAcc / 2;
        get_Quintic_Coe(posOrigin[ai], accPosEnd[ai], velCurrent[ai], velConst[ai], accCurrent[ai], 0,
                        tAcc, coeQuintic[ai]);
    }
    for (size_t i = 0; i != (N1 + 1); ++i)
    {
        double t = i * Ts;
        for (int ai = 0; ai != n; ++ai)
        {
            Quintic_Polynomi(t, coeQuintic[ai], &(posInterp[ai]));
            posacs[ai] = deg2rad(posInterp[ai]);
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        pLast = deg2rad(posInterp);
    }

    //(2)匀速段
    for (size_t j = 1; j != (N2 + 1); ++j)
    {
        for (int ai = 0; ai != n; ++ai)
        {
            posInterp[ai] += velConst[ai] * Ts;
            posacs[ai] = deg2rad(posInterp[ai]);
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        pLast = deg2rad(posInterp);
    }

    //(3)减速段
    for (int ai = 0; ai != n; ++ai)
    {
        get_Quintic_Coe(posInterp[ai], posTarget[ai], velConst[ai], 0, 0, 0,
                        tDec, coeQuintic[ai]);
    }
    for (size_t k = 1; k != (N3 + 1); ++k)
    {
        double t = k * Ts;
        for (int ai = 0; ai != n; ++ai)
        {
            Quintic_Polynomi(t, coeQuintic[ai], &(posInterp[ai]));
            posacs[ai] = deg2rad(posInterp[ai]);
        }

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posInterp[ai]);
        }
        pLast = deg2rad(posInterp);
    }
    return;
}

void General_6S::move_line_interp(const VectorXd &targetPoint,
                                  const VectorXd &originPoint, const VectorXd &originACS, double velCurrent, double accCurrent,
                                  double Ts, double maxVelper, double maxAccper, double maxDecelper,
                                  double maxJerk, std::deque<double> &deque)
{
    int n = 6;
    int mcsDimension = 6;

    int axisNum;
    VectorXd targetACS(n);

    bool moveDirection = true;

    // 计算路径长度
    double displacement = sqrt(pow((targetPoint[0] - originPoint[0]), 2) + pow((targetPoint[1] - originPoint[1]), 2) + pow((targetPoint[2] - originPoint[2]), 2));
    std::deque<double> rlst;
    std::deque<double> rlstMcs;
    std::deque<double> rlstAcs;
    double maxVelAcs, maxAccAcs, maxDecelAcs, displacementAcs;

    if (displacement > 0.2)
    {
        if (sqrt(maxAccper * displacement) < (0.98 * maxVelper))
        {
            for (int i = 0; i < 1000; i++)
            {
                maxVelper = 0.98 * maxVelper;
                maxAccper = 0.98 * maxAccper;
                maxDecelper = 0.98 * maxDecelper;
                if (sqrt(maxAccper * displacement) >= maxVelper)
                {
                    break;
                }
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelper / displacement, maxAccper / displacement,
                          maxDecelper / displacement, maxJerk / displacement, rlstMcs, velCurrent / displacement, accCurrent / displacement);
        calc_inverse_kin(rpy_2_tr(targetPoint), originACS, targetACS);
        displacementAcs = fabs(targetACS[0] - originACS[0]);
        axisNum = 0;
        for (int ai = 1; ai != n; ++ai)
        {
            if (displacementAcs < fabs(targetACS[ai] - originACS[ai]))
            {
                displacementAcs = fabs(targetACS[ai] - originACS[ai]);
                axisNum = ai;
            }
        }

        if (displacementAcs < 0.0001)
        {
            return;
        }
        else
        {
            maxVelAcs = motor_param.RatedVel_rpm[axisNum];
            maxAccAcs = motor_param.maxAcc[axisNum] * motor_param.RatedVel_rpm[axisNum];
            maxDecelAcs = motor_param.maxDecel[axisNum] * motor_param.RatedVel_rpm[axisNum];

            if (sqrt(maxAccAcs * displacementAcs) < maxVelAcs)
            {
                maxVelAcs = sqrt(maxAccAcs * displacementAcs);
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelAcs / displacementAcs, maxAccAcs / displacementAcs,
                          maxDecelAcs / displacementAcs, maxJerk / displacementAcs, rlstAcs, velCurrent / displacement, accCurrent / displacement);
        rlst = rlstAcs;
    }
    else
    {
        calc_inverse_kin(rpy_2_tr(targetPoint), originACS, targetACS);
        displacement = fabs(targetACS[0] - originACS[0]);
        axisNum = 0;
        for (int ai = 1; ai != n; ++ai)
        {
            if (displacement < fabs(targetACS[ai] - originACS[ai]))
            {
                displacement = fabs(targetACS[ai] - originACS[ai]);
                axisNum = ai;
            }
        }
        if (displacement < 0.0001)
        {
            return;
        }
        else
        {
            maxVelper = maxVelper / decare.maxvel * (motor_param.RatedVel[axisNum]);
            maxAccper = maxAccper / (decare.maxacc * decare.maxvel) * (motor_param.maxAcc[axisNum] * motor_param.RatedVel[axisNum]);
            maxDecelper = maxDecelper / (decare.maxdec * decare.maxvel) * (motor_param.maxDecel[axisNum] * motor_param.DeRatedVel[axisNum]);
            if (sqrt(maxAccper * displacement) < maxVelper)
            {
                maxVelper = sqrt(maxAccper * displacement);
            }
            if (maxAccper / maxVelper > 2)
            {
                maxAccper = 2 * maxVelper;
                maxDecelper = 2 * maxVelper;
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelper / displacement, maxAccper / displacement,
                          maxDecelper / displacement, maxJerk / displacement, rlst, velCurrent / displacement, accCurrent / displacement);
    }

    // 球面线性插补
    Matrix3d mOrigin = rpy_2_r(originPoint.segment(3, 3));
    Matrix3d mTarget = rpy_2_r(targetPoint.segment(3, 3));

    Vector3d pOrigin = originPoint.head(3);
    Vector3d pTarget = targetPoint.head(3);
    Vector3d pr;
    MatrixXd Tr(4, 4);
    VectorXd posr(mcsDimension);
    VectorXd posACS(n);
    VectorXd pLast(n);
    Quaternion<double> qr;
    Quaternion<double> qTarget(mTarget);
    Quaternion<double> qOrigin(mOrigin);

    for (int i = 0; i < 11; i++)
    {
        double r = i / 10.0;
        qr = qOrigin.slerp(r, qTarget);
        pr = pOrigin * (1 - r) + r * pTarget;
        Tr << qr.toRotationMatrix(), pr, MatrixXd::Zero(1, 3), 1;
        posr.head(6) << tr_2_MCS(Tr);
        if (i == 0)
        {
            pLast = originACS;
        }
        calc_inverse_kin(rpy_2_tr(posr), pLast, posACS);
        pLast = posACS;
    }
    for (std::deque<double>::iterator rit = rlst.begin(); rit != rlst.end(); ++rit)
    {
        double r = *rit;
        if (moveDirection)
        {
            qr = qOrigin.slerp(r, qTarget);
        }
        else
        {
            qr = qOrigin.slerpLongWay(r, qTarget);
        }
        pr = pOrigin * (1 - r) + r * pTarget;
        Tr << qr.toRotationMatrix(), pr, MatrixXd::Zero(1, 3), 1;

        posr.head(6) << tr_2_MCS(Tr);

        if (rit == rlst.begin())
        {
            pLast = originACS;
        }
        calc_inverse_kin(rpy_2_tr(posr), pLast, posACS);

        for (int ai = 0; ai != n; ++ai)
        {
            deque.push_back(posACS[ai]);
        }
        pLast = posACS;
    }
    return;
}

void General_6S::move_circle_interp(const Eigen::VectorXd &targetPoint,
                                    const Eigen::VectorXd &viaPoint,
                                    const Eigen::VectorXd &originPoint,
                                    const Eigen::VectorXd &originACS,
                                    double velCurrent, double accCurrent,
                                    double Ts,
                                    double maxVelper, double maxAccper, double maxDecelper,
                                    double maxJerk,
                                    std::deque<double> &deque)
{
    deque.clear();

    const int n = 6;
    if (targetPoint.size() != 6 || viaPoint.size() != 6 || originPoint.size() != 6 || originACS.size() != 6)
    {
        return;
    }

    // 1) 三点位置
    Eigen::Vector3d p0 = originPoint.head<3>();
    Eigen::Vector3d p1 = viaPoint.head<3>();
    Eigen::Vector3d p2 = targetPoint.head<3>();

    // 2) 姿态：起点取 originPoint，终点取 targetPoint
    Eigen::Quaterniond q0 = rpy_to_quat(originPoint(3), originPoint(4), originPoint(5));
    Eigen::Quaterniond q2 = rpy_to_quat(targetPoint(3), targetPoint(4), targetPoint(5));

    // 3) 建圆
    Eigen::Vector3d c, normal, u, v;
    double r = 0, th0 = 0, th2 = 0;
    if (!build_circle_from_3pts(p0, p1, p2, c, normal, r, u, v, th0, th2))
    {
        printf("build_circle_from_3pts\n");
        return;
    }

    // 4) 估计弧长与采样点数（你也可以改成用 maxVelper 等做严格时间规划）
    double arc_len = std::abs(th2 - th0) * r;
    if (arc_len < 1e-9)
    {
        return;
    }

    // 简单用“路径长度 / 速度”估计总时长（保持风格一致：velCurrent/accCurrent 也留着）
    // 这里 maxVelper 你在直线里是“百分比/比例”逻辑的话，请按你项目定义替换。
    double T = arc_len / std::max(1e-6, maxVelper);
    int N = std::max(2, (int)std::ceil(T / Ts) + 1);

    // 5) 逐点：圆弧位置 + slerp 姿态 -> IK -> push 6关节
    Eigen::VectorXd lastACS = originACS; // 用于 IK 种子
    for (int i = 0; i < N; i++)
    {
        double s = (N == 1) ? 1.0 : (double)i / (double)(N - 1);
        double th = th0 + (th2 - th0) * s;

        Eigen::Vector3d p = c + r * (std::cos(th) * u + std::sin(th) * v);
        Eigen::Quaterniond q = q0.slerp(s, q2);

        // 转为 6D pose: [x y z r p y]
        Eigen::Vector3d rpy = quat_to_rpy(q);
        Eigen::VectorXd pose(6);
        pose << p(0), p(1), p(2), rpy(0), rpy(1), rpy(2);

        // 反解得到关节角
        Eigen::VectorXd solACS(6);
        calc_inverse_kin(rpy_2_tr(pose), lastACS, solACS);

        for (int j = 0; j < n; j++)
            deque.push_back(solACS(j));
        lastACS = solACS;
    }
}

MatrixXd General_6S::rpy_2_tr(VectorXd posMCS) // 直角坐标转转移矩阵
{
    MatrixXd tr(4, 4);
    tr << rpy_2_r(posMCS.segment(3, 3)), posMCS.head(3), MatrixXd::Zero(1, 3), 1;
    return tr;
}

Vector3d General_6S::tr_2_rpy(MatrixXd m) // 转移矩阵转位姿
{
    Vector3d rpy;
    Matrix3d rot = m.block(0, 0, 3, 3);

    // ZYX欧拉角计算（yaw: Z轴, pitch: Y轴, roll: X轴）
    double yaw = atan2(rot(1, 0), rot(0, 0));                                              // Z轴旋转角
    double pitch = atan2(-rot(2, 0), sqrt(rot(2, 1) * rot(2, 1) + rot(2, 2) * rot(2, 2))); // Y轴旋转角
    double roll = atan2(rot(2, 1), rot(2, 2));                                             // X轴旋转角

    rpy << yaw, pitch, roll;
    return rpy;
}

MatrixXd General_6S::rpy_2_r(Vector3d rpy) // 位姿转旋转矩阵
{
    // ZYX顺序：先绕Z轴旋转yaw，再绕Y轴旋转pitch，最后绕X轴旋转roll
    double yaw = rpy(0);   // Z轴
    double pitch = rpy(1); // Y轴
    double roll = rpy(2);  // X轴

    Matrix3d Rz, Ry, Rx;
    Rz = AngleAxisd(yaw, Vector3d::UnitZ());
    Ry = AngleAxisd(pitch, Vector3d::UnitY());
    Rx = AngleAxisd(roll, Vector3d::UnitX());

    return Rz * Ry * Rx;
}

void General_6S::get_Quintic_Coe(double q0, double qf, double dq0, double dqf,
                                 double ddq0, double ddqf, double tf, Quintic_Coe &Coe)
{
    Coe.a0 = q0;
    Coe.a1 = dq0;
    Coe.a2 = ddq0 / 2.0;
    Coe.a3 = (20 * qf - 20 * q0 - (8 * dqf + 12 * dq0) * tf - (3 * ddq0 - ddqf) * tf * tf) / (2 * pow(tf, 3));
    Coe.a4 = (30 * q0 - 30 * qf + (14 * dqf + 16 * dq0) * tf + (3 * ddq0 - 2 * ddqf) * tf * tf) / (2 * pow(tf,
                                                                                                           4));
    Coe.a5 = (12 * qf - 12 * q0 - (6 * dq0 + 6 * dqf) * tf - (ddq0 - ddqf) * tf * tf) / (2 * pow(tf, 5));
}

int General_6S::sgn_Positive(double d)
{
    return d < -10e-5 ? -1 : 1;
}

// 五次多项式求解
void General_6S::Quintic_Polynomi(double r, Quintic_Coe &coe, double *qptr)
{
    if (qptr)
        *qptr = coe.a0 + coe.a1 * r + coe.a2 * pow(r, 2) + coe.a3 * pow(r, 3) + coe.a4 * pow(r, 4) + coe.a5 * pow(r, 5);
}

void General_6S::calc_Interp_5_1_5(double q0, double q1, double Ts,
                                   double maxVel, double maxAcc, double maxDecel, double maxJerk,
                                   std::deque<double> &seq, double beginVel, double beginAcc)
{
    double dis = q1 - q0;
    if (!maxVel)
        return;

    // 第一步：确定加（减）速段时间tAcc
    double tAcc = fabs((maxVel - beginVel) / maxAcc);
    double tDecel = fabs(maxVel / maxDecel);

    if (tAcc > maxVel / maxAcc)
    {
        tAcc = maxVel / maxAcc;
    }

    // 第二步：若全程视作匀速运动，确定最大运动时间T
    double T = fabs((dis - tAcc / 2 * beginVel) / maxVel);
    if (!T)
    {
        return;
    }

    // 第三步：确定匀速段时间tConst
    double tf = tAcc / 2 + T + tDecel / 2; // 最终整个过程运行时间为tf
    double tConst = tf - tAcc - tDecel;

    // 判断是否有匀速段
    if (tConst < 0.75 * Ts)
        tConst = 0;
    {
        // 第四步：确定加速段、匀速段、减速段的插补步数（N1,N2,N3）,并确定最终运动时间
        size_t N1 = static_cast<size_t>(tAcc / Ts);
        size_t N2 = static_cast<size_t>(tConst / Ts);
        size_t N3 = static_cast<size_t>(tDecel / Ts);
        if (N1 == 0)
        {
            N1 = 1;
        }
        tAcc = N1 * Ts;
        tDecel = N3 * Ts;
        tConst = N2 * Ts;

        T = tConst + tAcc / 2 + tDecel / 2;

        // 第五步：计算轴最终运行时的平均速度，就是有符号的maxVel
        double velConst = (dis - tAcc / 2 * beginVel) / T; // 有正负号

        // 第六步：轨迹插补，其中：用五次多项式对加速段和减速段进行插补
        seq.clear();
        double posInterp = 0; // 用于暂存轴某周期的插补点位置

        //(1)加速段插补 [ 第 0 ~ N1 点]
        // 计算五次多项式系数
        double accPosEnd; // 轴加速段的结束点位置
        Quintic_Coe coe;  // 轴的五次多项式
        accPosEnd = q0 + (velConst + beginVel) * tAcc / 2;
        get_Quintic_Coe(q0, accPosEnd, beginVel, velConst, beginAcc, 0, tAcc, coe);

        // 生成链表
        for (size_t i = 0; i != (N1 + 1); ++i) // i用于记录加速段插补点的序号
        {
            Quintic_Polynomi(i * Ts, coe, &posInterp);
            seq.push_back(posInterp);
        }

        //(2)匀速段插补 [ 第 (N1+1) ~ (N1+N2) 点]
        // 生成链表
        for (size_t j = 1; j != (N2 + 1); ++j) // j用于记录匀速段插补点的序号
        {
            posInterp += velConst * Ts;
            seq.push_back(posInterp);
        }

        //(3)减速段插补 [ 第 (N1+N2+1) ~ (N1+N2+N3) 点]
        // 计算五次多项式系数
        get_Quintic_Coe(posInterp, q1, velConst, 0, 0, 0, tDecel, coe);

        // 生成链表
        for (size_t k = 1; k != (N3 + 1); ++k) // k用于记录减速段插补点的序号
        {
            Quintic_Polynomi(k * Ts, coe, &posInterp);
            seq.push_back(posInterp);
        }
    }
    return;
}
