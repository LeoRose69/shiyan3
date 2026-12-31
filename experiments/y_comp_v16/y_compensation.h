#pragma once

// 仅在规划线程使用。输入是已预检的 1 ms 轨迹，不使用关节反馈作实时纠偏。
// 本次证据只覆盖绘图区附近的 10 mm 直线，拒绝把该模型用于其它分支或姿态。
static bool yExperimentPose(const double q[6], const double xyz[3]) {
    const double center[] = {59.98, 0.34, 82.70, 6.96, -89.99, 0.015};
    const double centerMm[] = {81.77, 523.39, 298.43};
    for (int j=0; j<6; ++j)
        if (!(fabs(q[j]-center[j]) <= 1.0)) return false;
    for (int i=0; i<3; ++i)
        if (!(fabs(1000*xyz[i]-centerMm[i]) <= 5.0)) return false;
    return true;
}

static bool yExperimentAllowed(char axis, double mm, double speed) {
    return axis=='Y' && mm==10 && (speed==1 || speed==1.25 || speed==1.5 || speed==2);
}

// 时间差的整数毫秒近似。只改 J2、J3，首尾原位，方向切换时不跨越停留段。
// 整程共用一个比例，避免逐样本硬截断。回算实际指令后再逐点检验。
static bool prepareYExperiment(const deque<double>& path, deque<double>& adjusted, int direction) {
    const int n = int(path.size()/6);
    if (&path==&adjusted || path.size()%6 || n<301 || n>11000 ||
        (direction!=1 && direction!=-1)) return false;
    const int halfLag = 37;
    const double rad = M_PI/180.;
    struct Sample { double j2, j3, base[3]; };
    vector<Sample> delta(n);
    double maxBound=0, maxHeight=0;
    auto poseMm = [](const double q[6], double xyz[3]) {
        double rpy[3];
        if (!allFinite(q) || !calcToolPose(q,xyz,rpy)) return false;
        for (int j=0; j<3; ++j) {
            xyz[j]*=1000;
            if (!std::isfinite(xyz[j]) || !std::isfinite(rpy[j])) return false;
        }
        return true;
    };
    for (int i=0; i<n; ++i) {
        if ((i%128)==0 && (g_cancel_seq.load() || NeedPowerOff.load())) return false;
        const int k=6*i;
        double q[6], xyz[3];
        copy_n(path.begin()+k,6,q);
        Sample& s=delta[i];
        if (!poseMm(q,s.base)) return false;
        const double u=min(1., min(i,n-1-i)/150.);
        const double fade=u*u*(3.-2.*u);
        s.j2=fade*(path[min(i+halfLag,n-1)*6+1]-q[1]);
        s.j3=fade*(path[max(i-halfLag,0)*6+2]-q[2]);
        // 连杆最大力臂上界，191 mm 偏置平行于两根轴。
        maxBound=max(maxBound,rad*(1085.5*fabs(s.j2)+660.5*fabs(s.j3)));
        q[1]+=s.j2;
        q[2]+=s.j3;
        if (!poseMm(q,xyz)) return false;
        maxHeight=max(maxHeight,fabs(xyz[2]-s.base[2]));
    }
    if (!(maxHeight>1e-6 && maxBound>1e-6) ||
        fabs(delta.back().base[1]-delta.front().base[1]-direction*10.)>.001) return false;
    const double scale=min(1.,min(.1499/maxBound,.0599/maxHeight));
    deque<double> candidate;
    double previousStep[6]={}, previousOffset[2]={}, previousSlope[2]={};
    for (int i=0; i<n; ++i) {
        if ((i%128)==0 && (g_cancel_seq.load() || NeedPowerOff.load())) return false;
        const Sample& s=delta[i];
        const int k=6*i;
        double q[6], xyz[3];
        copy_n(path.begin()+k,6,q);
        q[1]+=scale*s.j2;
        q[2]+=scale*s.j3;
        if (!poseMm(q,xyz)) return false;
        const double dz=xyz[2]-s.base[2];
        if (fabs(dz)>.06 || hypot(hypot(xyz[0]-s.base[0],xyz[1]-s.base[1]),dz)>.15 ||
            fabs(s.base[2]-delta.front().base[2])>.001 || fabs(s.base[0]-delta.front().base[0])>.001 ||
            direction*dz>1e-6 || (i && direction*(s.base[1]-delta[i-1].base[1]) < -1e-6))
            return false;
        for (int j=0; j<6; ++j) {
            if ((i==0 || i==n-1) && q[j]!=path[k+j]) return false;
            const double step=i ? q[j]-candidate[k-6+j] : 0;
            if (fabs(step)>.05 || (i>1 && fabs(step-previousStep[j])>.0001)) return false;
            previousStep[j]=step;
            if (j==1 || j==2) {
                const double offset=q[j]-path[k+j], slope=offset-previousOffset[j-1];
                if (fabs(offset)>.01 || fabs(slope)>.0001 ||
                    fabs(slope-previousSlope[j-1])>.00001) return false;
                previousOffset[j-1]=offset;
                previousSlope[j-1]=slope;
            }
            candidate.push_back(q[j]);
        }
    }
    adjusted.swap(candidate);
    return true;
}
