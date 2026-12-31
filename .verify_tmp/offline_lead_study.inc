// 纯数学敏感性测试。只收集统计量，绝不生成可下发的轨迹或修改控制参数。
// 在 replay_ipc_path.cpp 的每段 IK 预检后运行。单位为度、毫秒和毫米。
{
    // J2 单轴对 Z 的导数绝对值上界，用三角函数系数之和保守限幅。
    const double mmPerDegree = (425 + 330 + 164 + 166.5) * M_PI / 180;
    const double limitDeg = 0.15 / mmPerDegree;
    auto height = [](double b, double c, double d, double e) {
        const double r = M_PI/180;
        return 425*cos(b*r) + 330*cos((b+c)*r) + 164*cos((b+c+d)*r)
               + 166.5*sin(e*r)*sin((b+c+d)*r);
    };
    for (int speed : {1, 3, 5, 10, 30}) {
        deque<double> samples;
        if (!buildDrawStrokeTraj(path, speed, samples)) return 3;
        const long n = long(samples.size()/6);
        for (int tau2 : {50, 75, 110, 145, 180}) {
            const double a2 = 1-exp(-1./tau2), a3 = 1-exp(-1./75), a4 = 1-exp(-1./77);
            double b=samples[1], bc=b, c=samples[2], d=samples[3], e=samples[4];
            double reference=b, raw=0, adjusted=0, cmdChange=0, rawSq=0, adjSq=0;
            double maxStep=0, previous=b;
            // 每段从静止开始。末端继续观察 1 s，避免只统计运动过程。
            for (long k=0; k<n+1000; ++k) {
                const long i=6*min(k,n-1);
                const double q2=samples[i+1], q3=samples[i+2], q4=samples[i+3], q5=samples[i+4];
                const double z=height(q2,q3,q4,q5);
                // 仅在假设的一阶模型中让 J2 接近 J3 的响应，首尾 150 ms 平滑退至零。
                const double fade=max(0.,min(1.,min(k,n-1-k)/150.));
                const double lead=(a3/(1-exp(-1./145))-1)*(q2-reference);
                const double correction=fade*fade*(3-2*fade)*max(-limitDeg,min(limitDeg,lead));
                if (k==0 || k>=n-1) assert(correction==0);
                reference+=a3*(q2-reference);
                const double qb=q2+correction;
                cmdChange=max(cmdChange,fabs(height(qb,q3,q4,q5)-z));
                maxStep=max(maxStep,fabs(qb-previous));
                previous=qb;
                b+=a2*(q2-b); bc+=a2*(qb-bc);
                c+=a3*(q3-c); d+=a4*(q4-d); e+=a3*(q5-e);
                // 两种误差始终相对原图目标，不能通过挪动基准缩小误差。
                const double u=height(b,c,d,e)-z, v=height(bc,c,d,e)-z;
                raw=max(raw,fabs(u)); adjusted=max(adjusted,fabs(v));
                rawSq+=u*u; adjSq+=v*v;
            }
            assert(isfinite(adjusted) && cmdChange<=0.15000001 && maxStep<0.05);
            printf("LEAD,%d,%zu,%d,%ld,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n",
                   speed,m+1,tau2,n+1000,raw,adjusted,rawSq,adjSq,cmdChange,maxStep);
        }
    }
}
