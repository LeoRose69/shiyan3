// 离线探针: 在当前运动学参数下计算绘画区域的逆解与关节插值弓起 (仅本机验证, 不进仓库主线)
#include <cstdio>
#include <cmath>
#include <vector>
#include "../general_6s.h"
using namespace std;
using namespace Eigen;

static bool ik_solve(General_6S* g, double x, double y, double z, const double rpy[3], VectorXd& prev, VectorXd& sol, double& err) {
    if (sol.size() != 6) sol.resize(6);
    VectorXd pose(6);
    pose << x, y, z, rpy[0], rpy[1], rpy[2];
    g->calc_inverse_kin(g->rpy_2_tr(pose), prev, sol);
    MatrixXd T;
    g->calc_forward_kin(sol, T);
    VectorXd c = g->tr_2_MCS(T);
    err = sqrt(pow(c[0]-x,2)+pow(c[1]-y,2)+pow(c[2]-z,2));
    return err < 0.002;
}
static void fk(General_6S* g, const VectorXd& q, double out[3]) {
    MatrixXd T;
    g->calc_forward_kin(q, T);
    VectorXd c = g->tr_2_MCS(T);
    out[0]=c[0]; out[1]=c[1]; out[2]=c[2];
}

int main() {
    General_6S* g = new General_6S();
    // 与 web_control.cpp setup_robot_params 完全一致
    DH_param dh;
    dh.a[0]=0.0; dh.a[1]=0; dh.a[2]=249.356; dh.a[3]=220.574; dh.a[4]=0.0; dh.a[5]=0.0;
    dh.alpha[0]=M_PI*0/180; dh.alpha[1]=M_PI*(-90)/180; dh.alpha[2]=M_PI*0/180;
    dh.alpha[3]=M_PI*180/180; dh.alpha[4]=M_PI*90/180; dh.alpha[5]=M_PI*90/180;
    dh.d[0]=176; dh.d[1]=162.968; dh.d[2]=-158; dh.d[3]=-106; dh.d[4]=-106.21; dh.d[5]=138.5;
    dh.theta[0]=M_PI*0/180; dh.theta[1]=M_PI*(-90)/180; dh.theta[2]=M_PI*0/180;
    dh.theta[3]=M_PI*(-90)/180; dh.theta[4]=M_PI*0/180; dh.theta[5]=M_PI*0/180;
    Decare_Para decare; decare.maxacc=5; decare.maxdec=-5; decare.maxjerk=10000; decare.maxvel=3000;
    Motor_Param mp;
    const double zero_new[6]={39.702530,142.877884,70.585785,-5.778122,-29.757156,18.001099};
    const int dir_new[6]={-1,-1,1,-1,-1,-1};
    const double rpm_new[6]={49.5,49.5,49.5,34.6,34.6,34.6};
    for(int i=0;i<6;i++){ mp.encoder.reducRatio[i]=1; mp.encoder.singleTurnEncoder[i]=zero_new[i];
        mp.encoder.direction[i]=dir_new[i]; mp.encoder.deviation[i]=0; mp.encoder.encoderResolution[i]=19;
        mp.RatedVel_rpm[i]=rpm_new[i]; mp.maxAcc[i]=1.0; mp.maxDecel[i]=-1.0; mp.maxRotSpeed[i]=5000;
        mp.RatedVel[i]=mp.RatedVel_rpm[i]*6/mp.encoder.reducRatio[i]; mp.DeRatedVel[i]=-mp.RatedVel[i]; }
    g->set_param(mp.encoder, mp, dh, decare);

    const double rpy[3] = {-M_PI/2, 0.0, -M_PI};  // yaw -90, pitch 0, roll -180 (示教器俯姿读数)
    const double cx=0.140, cy=0.477, cz=0.288;

    // 起点参考: 机械零位附近的腕部参考不可靠, 从区域中心开始逐点连续求解
    VectorXd prev(6); prev << 0,0,90,0,-90,0;
    VectorXd solC;
    double errC=1e9;
    bool okc = ik_solve(g, cx, cy, cz, rpy, prev, solC, errC);
    printf("center ok=%d err=%.4fmm q=[%.2f %.2f %.2f %.2f %.2f %.2f]\n", (int)okc, errC*1000,
           solC[0],solC[1],solC[2],solC[3],solC[4],solC[5]);

    // 网格扫描: 每行从左到右连续求解, 看关节5与步进
    const double xs[5] = {0.030,0.085,0.140,0.195,0.250};
    const double ys[5] = {0.367,0.422,0.477,0.532,0.587};
    printf("\ngrid (x,y) -> err_mm, q3, q5, maxstep_from_prev_deg:\n");
    VectorXd rowPrev = solC;
    for(int yi=0; yi<5; yi++){
        VectorXd p = (yi==2)? solC : rowPrev;
        if(yi!=2){ double e; ik_solve(g, xs[2], ys[yi], cz, rpy, rowPrev, p, e); }
        for(int xi=0; xi<5; xi++){
            VectorXd sol; double err=1e9;
            bool ok = ik_solve(g, xs[xi], ys[yi], cz, rpy, p, sol, err);
            double step=0; for(int j=0;j<6;j++) step=max(step, fabs(sol[j]-p[j]));
            printf(" (%.0f,%.0f) ok=%d err=%.3f q3=%.1f q5=%.1f step=%.2f\n",
                   xs[xi]*1000, ys[yi]*1000, (int)ok, err*1000, sol[2], sol[4], step);
            p = sol;
        }
        rowPrev = p;
    }

    // 弓起: 沿 +Y 取一段, IK 点间距 L, 关节线性插值中点 FK 与直线中点比较 (dz 为正=抬起)
    printf("\nbow test (+Y direction, joint-linear midpoint vs straight midpoint):\n");
    const double testX[3] = {0.030, 0.140, 0.250};
    const double spacings[3] = {0.0025, 0.0005, 0.010};
    for(int ti=0; ti<3; ti++){
        for(int si=0; si<3; si++){
            double L = spacings[si];
            double y0 = cy - 0.05;
            VectorXd q0, q1; double e0,e1;
            VectorXd pref = solC;
            ik_solve(g, testX[ti], y0, cz, rpy, pref, q0, e0);
            VectorXd pref2 = q0;
            ik_solve(g, testX[ti], y0+L, cz, rpy, pref2, q1, e1);
            VectorXd qm = (q0+q1)*0.5;
            double mid[3]; fk(g, qm, mid);
            double dz = (mid[2]-cz)*1000.0;
            double dy = (mid[1]-(y0+L/2))*1000.0;
            printf(" x=%.0fmm L=%.1fmm dz=%+.3fmm dy=%+.3fmm q5a=%.1f q5b=%.1f\n",
                   testX[ti]*1000, L*1000, dz, dy, q0[4], q1[4]);
        }
    }
    // 同样测 -Y 方向 (从上往下画) 对照
    printf("\nbow test (-Y direction):\n");
    for(int ti=0; ti<3; ti++){
        double L=0.0025; double y0 = cy + 0.05;
        VectorXd q0,q1; double e0,e1; VectorXd pref=solC;
        ik_solve(g, testX[ti], y0, cz, rpy, pref, q0, e0);
        VectorXd pref2=q0;
        ik_solve(g, testX[ti], y0-L, cz, rpy, pref2, q1, e1);
        VectorXd qm=(q0+q1)*0.5; double mid[3]; fk(g,qm,mid);
        printf(" x=%.0fmm dz=%+.3fmm\n", testX[ti]*1000, (mid[2]-cz)*1000.0);
    }
    // 不 delete: 本地 axis.cpp 未定义 Axis::~Axis, 显式删除会触发未定义符号
    // ---- 整条直线轨迹对比: 当前关节插值 vs 逐毫秒笛卡尔逆解 ----
    {
        const double X0 = cx, Z0 = cz;
        const double Y0 = cy - 0.040, Y1 = cy + 0.040;
        const double Lmm = (Y1 - Y0) * 1000.0;
        const double V = 30.0, A = 250.0;
        double Vp, ta, tc;
        double daCruise = V * V / (2.0 * A);
        if (2.0 * daCruise >= Lmm) { Vp = sqrt(A * Lmm); ta = Vp / A; tc = 0.0; }
        else { Vp = V; ta = V / A; tc = (Lmm - 2.0 * daCruise) / V; }
        const double da = Vp * Vp / (2.0 * A);
        const double T0 = 2.0 * ta + tc;
        auto sAt = [&](double te) -> double {
            if (te <= 0.0) return Y0;
            if (te >= T0) return Y1;
            if (te < ta) return Y0 + 0.5 * A * te * te / 1000.0;
            if (te < ta + tc) return Y0 + (da + Vp * (te - ta)) / 1000.0;
            double tr = T0 - te;
            return Y1 - 0.5 * A * tr * tr / 1000.0;
        };
        int N = (int)ceil(T0 * 1000.0) + 1;
        struct IkPt { double q[6]; double y; };
        auto buildDense = [&](double spacing) {
            vector<IkPt> pts;
            VectorXd prev = solC;
            int steps = max(1, (int)ceil((Y1 - Y0) / spacing));
            for (int i = 0; i <= steps; i++) {
                double yy = Y0 + (Y1 - Y0) * i / steps;
                VectorXd sol; double err = 1e9;
                ik_solve(g, X0, yy, Z0, rpy, prev, sol, err);
                IkPt p; for (int j = 0; j < 6; j++) p.q[j] = sol[j];
                p.y = yy;
                pts.push_back(p);
                prev = sol;
            }
            return pts;
        };
        auto jointAt = [&](const vector<IkPt>& pts, double yy) {
            VectorXd q(6);
            if (yy <= pts.front().y) { for (int j=0;j<6;j++) q[j]=pts.front().q[j]; return q; }
            if (yy >= pts.back().y) { for (int j=0;j<6;j++) q[j]=pts.back().q[j]; return q; }
            size_t lo = 0, hi = pts.size() - 1;
            while (hi - lo > 1) { size_t mid = (lo + hi) / 2; if (pts[mid].y <= yy) lo = mid; else hi = mid; }
            double span = pts[hi].y - pts[lo].y;
            double f = span > 0 ? (yy - pts[lo].y) / span : 0.0;
            for (int j = 0; j < 6; j++) q[j] = pts[lo].q[j] + (pts[hi].q[j] - pts[lo].q[j]) * f;
            return q;
        };
        struct Metrics { double maxDev=0, maxDz=0, rmsDev=0, maxD2=0, rmsD2=0, maxVelJump=0; };
        auto analyze = [&](const vector<VectorXd>& qs, const char* name) {
            Metrics mt;
            double sumDev = 0.0, sumD2 = 0.0;
            int cntD2 = 0;
            for (int i = 0; i < (int)qs.size(); i++) {
                double te = i * 0.001;
                double desY = sAt(te);
                double xyz[3]; fk(g, qs[i], xyz);
                double dev = sqrt(pow(xyz[0]-X0,2) + pow(xyz[1]-desY,2) + pow(xyz[2]-Z0,2)) * 1000.0;
                double dz = fabs(xyz[2] - Z0) * 1000.0;
                mt.maxDev = max(mt.maxDev, dev);
                mt.maxDz = max(mt.maxDz, dz);
                sumDev += dev * dev;
                if (i >= 2) {
                    for (int j = 0; j < 6; j++) {
                        double d2 = qs[i][j] - 2.0 * qs[i-1][j] + qs[i-2][j];
                        mt.maxD2 = max(mt.maxD2, fabs(d2));
                        sumD2 += d2 * d2;
                        cntD2++;
                    }
                }
                if (i >= 2) {
                    // velocity jump between consecutive samples (deg/ms change per ms)
                    double vjump = 0.0;
                    for (int j = 0; j < 6; j++) {
                        double vNow = qs[i][j] - qs[i-1][j];
                        double vPrev = qs[i-1][j] - qs[i-2][j];
                        vjump = max(vjump, fabs(vNow - vPrev));
                    }
                    mt.maxVelJump = max(mt.maxVelJump, vjump);
                }
            }
            mt.rmsDev = sqrt(sumDev / max(1, (int)qs.size()));
            mt.rmsD2 = cntD2 ? sqrt(sumD2 / cntD2) : 0.0;
            printf(" %-28s N=%d maxDev=%.4fmm rmsDev=%.4fmm maxDz=%.4fmm maxD2=%.6fdeg rmsD2=%.6fdeg maxVelJump=%.6f\n",
                   name, (int)qs.size(), mt.maxDev, mt.rmsDev, mt.maxDz, mt.maxD2, mt.rmsD2, mt.maxVelJump);
            return mt;
        };
        vector<IkPt> dense05 = buildDense(0.0005);
        vector<IkPt> dense25 = buildDense(0.0025);
        vector<IkPt> ends = buildDense(10.0);
        vector<VectorXd> qA, qB, qC, qD;
        {
            VectorXd prev = solC;
            // warm start the per-ms cartesian IK from the line start
            VectorXd warm; double ew;
            ik_solve(g, X0, Y0, Z0, rpy, prev, warm, ew);
            prev = warm;
            for (int i = 0; i < N; i++) {
                double yy = sAt(i * 0.001);
                qA.push_back(jointAt(dense05, yy));
                qB.push_back(jointAt(dense25, yy));
                qC.push_back(jointAt(ends, yy));
                VectorXd sol; double err = 1e9;
                ik_solve(g, X0, yy, Z0, rpy, prev, sol, err);
                qD.push_back(sol);
                prev = sol;
            }
        }
        printf("\nwhole-line comparison (+Y, 80mm, V=30mm/s, A=250):\n");
        analyze(qA, "A joint-interp 0.5mm");
        analyze(qB, "B joint-interp 2.5mm");
        analyze(qC, "C joint-interp ends");
        analyze(qD, "D cartesian IK per ms");
        // smoothed version of A: centered moving average window 21 samples (keeps endpoints)
        vector<VectorXd> qAs = qA;
        const int W = 21, HW = 10;
        for (int i = 0; i < (int)qA.size(); i++) {
            int lo = max(0, i - HW), hi = min((int)qA.size() - 1, i + HW);
            for (int j = 0; j < 6; j++) {
                double s = 0.0;
                for (int k = lo; k <= hi; k++) s += qA[k][j];
                qAs[i][j] = s / (hi - lo + 1);
            }
        }
        for (int j = 0; j < 6; j++) { qAs.front()[j] = qA.front()[j]; qAs.back()[j] = qA.back()[j]; }
        analyze(qAs, "E A + movingavg21");
    }
    return 0;
}
