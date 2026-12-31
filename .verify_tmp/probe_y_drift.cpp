// 离线数值实验。只调用数学运算，不启动 HTTP、实时线程或总线。
#ifndef S5_LOCAL_DEMO
#error Compile the offline probe with -DS5_LOCAL_DEMO and the verification stubs
#endif
#define main unused_server_main
#include "../web_control.cpp"
#undef main
#include <cassert>

static double zmm(const double* q) {
    double xyz[3], rpy[3];
    assert(calcToolPose(q,xyz,rpy));
    return 1000*xyz[2];
}
static double quantize(double deg,int j) {
    int inc; double v;
    g_general_6s->angleToInc(deg,inc,j);
    g_general_6s->incToAngle(inc,v,j);
    return v;
}

// 复现旧分块法，每次在上一块还剩 40 点时采样。假设各轴基础延迟 5 ms，
// slow 指定额外迟 5 ms 的轴。非实测，忽略摩擦、刚度、TCP 偏置和传感噪声。
static void simulate(const deque<double>& nom,int slow,bool old,double z0) {
    const int n=nom.size()/6;
    vector<double> sent(n*6);
    double corr[6]={}, desired[6]={};
    double peak=0, physical=0, end=0;
    auto feedback=[&](int t,int j) {
        return sent[6*max(0,t-5-(j==slow?5:0))+j];
    };
    for(int start=0;start<n;start+=100) {
        if(start && old) {
            int exec=start-40, best=0;
            double cost=1e99;
            for(int k=max(0,exec-250);k<start;k++) {
                double sum=0;
                for(int j=0;j<6;j++) {
                    double d=feedback(exec-1,j)-nom[k*6+j];
                    sum+=d*d;
                }
                if(sum<cost) {best=k;cost=sum;}
            }
            for(int j=0;j<6;j++) desired[j]=max(-0.75,min(0.75,feedback(exec-1,j)-nom[6*best+j]));
        }
        for(int i=start;i<min(n,start+100);i++) {
            double qa[6];
            for(int j=0;j<6;j++) {
                corr[j]+=(desired[j]-corr[j])*0.005;
                sent[6*i+j]=quantize(nom[6*i+j]+corr[j],j);
                qa[j]=feedback(i,j);
            }
            end=zmm(&sent[6*i])-z0;
            peak=max(peak,fabs(end));
            physical=max(physical,fabs(zmm(qa)-z0));
        }
    }
    printf("extraDelayAxis=%d %s  cmdEnd=%+.5f  cmdMax=%.5f  simulatedFeedbackMax=%.5f mm\n",slow+1,old?"old":"nom",end,peak,physical);
    if(!old) assert(peak<0.03);
}
// 同一假设姿态、相同 5mm 线段。延迟仅是假设，真实姿态和各轴动态未知。
static void compareXY() {
    for(int axis=0;axis<2;++axis) {
        VectorXd seed(6);seed<<0,0,90,0,-90,0;
        vector<DrawIkPoint> path;
        for(int i=0;i<=10;++i) {
            VectorXd p(6),q(6);p<<.140,.513199,.3285095,-M_PI/2,0,-M_PI;
            p[axis]+=.0005*i;
            MatrixXd frame=g_general_6s->rpy_2_tr(p),back;
            g_general_6s->calc_inverse_kin(frame,seed,q);
            g_general_6s->calc_forward_kin(q,back);
            assert(poseMatches(back,frame,1e-7,1e-7));
            DrawIkPoint pt;
            pt.cum=.0005*i;
            for(int j=0;j<6;++j)pt.q[j]=q[j];
            path.push_back(pt);seed=q;
        }
        printf("axis=%c joint delta deg:",axis?'Y':'X');
        for(int j=0;j<6;++j)printf(" %+.5f",path.back().q[j]-path.front().q[j]);
        puts("");
        for(int speed:{1,5}) {
            deque<double> plan;
            assert(buildDrawStrokeTraj(path,speed,plan));
            double cmd=0,common=0,diff=0;
            for(int k=0;k<int(plan.size()/6)+180;++k) {
                double q[6];
                for(int mode:{0,1,2}) {
                    for(int j=0;j<6;++j) {
                        int delay=mode==0?0:100+((mode==2 && j==1)?50:0);
                        int n=max(0,min(k-delay,int(plan.size()/6)-1));
                        q[j]=plan[6*n+j];
                    }
                    double &peak=mode==0?cmd:mode==1?common:diff;
                    peak=max(peak,fabs(zmm(q)-328.5095));
                }
            }
            printf("axis=%c speed=%d nominal=%.7f delay100=%.7f delay100J2extra50=%.5f mm\n",
                   axis?'Y':'X',speed,cmd,common,diff);
            assert(cmd<.0001 && fabs(cmd-common)<1e-9);
        }
    }
}

// 停止前偏差与停止后读数分别模拟。没有总线或实时线程，不启动 HTTP。
static void injectZFault(const deque<double>& draw, double mm, bool hold) {
    VectorXd start(6);
    for(int j=0;j<6;j++)start[j]=draw[j];
    auto shifted=[&](double delta) {
        VectorXd goal(6),q(6);
        goal<<.14,.437,.288+delta/1000,-M_PI/2,0,-M_PI;
        g_general_6s->calc_inverse_kin(g_general_6s->rpy_2_tr(goal),start,q);
        assert(fabs(zmm(q.data())-288-delta)<1e-6);
        return q;
    };
    VectorXd actual=shifted(mm),after=shifted(mm>0?10:-10);
    assert((actual-start).cwiseAbs().maxCoeff()<2);
    auto update=[&](long k,const VectorXd& q) {
        lock_guard<mutex> lk(g_status_mutex);
        g_robot_status.is_demo=true;
        g_robot_status.sample_count=k;
        g_robot_status.sample_us=steadyUs();
        for(int j=0;j<6;j++)g_robot_status.joint_angles[j]=q[j];
    };
    PowerStatus.store(true);
    g_cancel_seq.store(false);
    g_stop_requested.store(false);
    update(0,start);
    thread publish([&] {
        while(true) {
            {lock_guard<mutex> lk(g_pending_mutex); if(!g_pending_traj.empty()) break;}
            usleep(500);
        }
        if(hold){update(1,start);usleep(40000);}
        update(1,actual);
        for(int i=0;i<200 && !g_stop_requested.load();++i) usleep(1000);
        assert(g_stop_requested.load());
        for(int i=0;i<20;++i) {
            {lock_guard<mutex> lk(g_pending_mutex);assert(g_pending_traj.empty());}
            update(1,i<10?after:start);
            usleep(10000);
        }
    });
    {
        DrawTrace trace('Y');
        deque<double> part(draw.begin(),hold?draw.begin()+6:draw.end());
        assert(!streamDrawStroke(part,1,trace,true));
    }
    publish.join();
    assert(g_cancel_seq.load() && g_stop_requested.load() && g_pending_traj.empty());
    auto snapshot=g_trace_store.latest();
    assert(snapshot);
    const auto &rows=snapshot->rows;
    assert(rows.size()>5 && (!hold || string(rows.front().phase)=="move"));
    const auto &trip=rows[hold?1:0];
    assert(string(trip.phase)=="trip" && fabs(trip.dz-mm)<1e-5);
    assert(fabs(rows.back().dz)<1e-5 && string(rows.back().phase)=="after_stop");
    size_t next=0;
    string csv;
    while (next<rows.size()) csv+=snapshot->chunk(next);
    assert(csv.find(mm>0?",10.0000000,":",-10.0000000,")!=string::npos);
    printf("PASS trip %+.3f mm, hold=%d, after-stop 10 mm magnitude retained, no requeue\n",mm,hold);
}
int main() {
    g_general_6s=new General_6S();
    setup_robot_params();
    compareXY();
    for(int dir : {1,-1}) {
        VectorXd seed(6);seed<<0,0,90,0,-90,0;
        VectorXd a(6);a<<0.14,0.477-dir*.04,.288,-M_PI/2,0,-M_PI;
        VectorXd b=a;b[1]+=dir*.08;
        vector<DrawIkPoint> knots;
        for(int i=0;i<=160;i++){
            VectorXd pose=a+(b-a)*(i/160.);
            MatrixXd goal=g_general_6s->rpy_2_tr(pose),actual;
            VectorXd q(6);
            g_general_6s->calc_inverse_kin(goal,seed,q);
            g_general_6s->calc_forward_kin(q,actual);
            assert(poseMatches(actual,goal,1e-7,1e-7));
            DrawIkPoint v;v.cum=i*.0005;
            for(int j=0;j<6;j++)v.q[j]=q(j);
            seed=q;knots.push_back(v);
        }
        deque<double> draw,line;
        assert(buildDrawStrokeTraj(knots,30,draw));
        VectorXd q0=Map<VectorXd>(knots.front().q,6);
        g_general_6s->move_line_interp(b,a,q0,0,0,.001,30,270,270,60,line);
        for(auto* seq : {&draw,&line}) {
            double peak=0,quant=0,xyz[3],rpy[3];
            assert(seq->size()>6 && seq->size()%6==0);
            for(size_t k=0;k<seq->size();k+=6) {
                double q[6],qc[6];
                for(int j=0;j<6;j++){q[j]=(*seq)[k+j];qc[j]=quantize(q[j],j);}
                assert(calcToolPose(q,xyz,rpy));
                peak=max(peak,fabs(xyz[2]*1000-288));
                quant=max(quant,fabs(zmm(qc)-288));
            }
            printf("\n%+dY %s N=%zu endY=%.5f nominalMaxZ=%.7f incMaxZ=%.7f mm\n",dir,seq==&draw?"draw":"MoveL",seq->size()/6,xyz[1]*1000,peak,quant);
            assert(peak<.001 && quant<.03 && fabs(xyz[1]-b[1])<1e-5);
        }
        for(int slow=-1;slow<6;slow++)for(bool old : {false,true})simulate(draw,slow,old,288);
        if(dir==1) {
            injectZFault(draw,.502,false);
            injectZFault(draw,-.567,false);
            injectZFault(draw,.8,true);
        }
    }
}
