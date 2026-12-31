// Offline arithmetic only. No fieldbus, threads, or HTTP. Driven by compare_wtx_trace.py.
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>
#include "general_6s.h"
using namespace std;
using namespace Eigen;
#include "draw_plan.inc"
Axis::~Axis() = default;

// Simulate the consumption of a command every millisecond. Simulated feedback is
// a delayed copy of the encoded targets. No inference of physical peak error.
struct Replay {
    General_6S& arm;
    const int* lag;
    atomic<long> g_sample_counter{0};
    atomic<bool> g_cancel_seq{false};
    vector<double> sent;
    vector<double> degrees;

    Replay(General_6S& r, const int* delays):arm(r),lag(delays) {}
    void usleep(int micros) {
        assert(micros==2000);
        g_sample_counter.fetch_add(2);
        assert(g_sample_counter.load()<=(long)sent.size()/6);
    }
    void setLastError(const string&) { g_cancel_seq.store(true); }
    void getSnapshotJoints(double* q) {
        int n=(int)g_sample_counter.load();
        assert(n%10==0);  // fixed 10 ms publication phase for this experiment
        for(int j=0;j<6;++j) q[j]=degrees[max(0,n-1-lag[j])*6+j];
    }
    void enqueueTraj(const deque<double>& block) {
        assert(block.size()%6==0);
        for(double q:block) {
            int j=sent.size()%6,inc;
            double angle;
            arm.angleToInc(q,inc,j);
            arm.incToAngle(inc,angle,j);
            degrees.push_back(angle);
            sent.push_back(q);
        }
    }
    bool legacy(const deque<double>& plan) {
        vector<double> nom(plan.begin(),plan.end());
        size_t totalSamples=nom.size()/6;
        ostringstream cout; // historical console diagnostics stay out of numeric CSV
#include "old_loop.inc"
        return chunkOk;
    }
    double z(const VectorXd& q) {
        MatrixXd t;
        arm.calc_forward_kin(q,t);
        return t(2,3)*1000 - 288;
    }
    void report(const char* name, double speed, int dir, const char* method,
                const deque<double>& nominal, ostream& curve) {
        double peak=0,last=0,resp=0,peakUnquantized=0,third=0,twoThirds=0;
        int count=(int)sent.size()/6;
        assert(count>0);
        for(int k=0;k<count;++k) {
            VectorXd q(6),qfb(6),raw(6);
            for(int j=0;j<6;++j) {
                q[j]=degrees[k*6+j];
                qfb[j]=degrees[max(0,k-lag[j])*6+j];
                raw[j]=sent[k*6+j];
            }
            double actual=z(qfb);
            last=z(q);
            if(string(name)=="long" && lag[1]==25 && lag[2]==5 &&
               (k%10==0 || k==count-1)) {
                VectorXd ref(6);
                for(int j=0;j<6;++j)ref[j]=nominal[6*k+j];
                MatrixXd pose;arm.calc_forward_kin(ref,pose);
                curve<<method<<","<<(dir>0?"+Y":"-Y")<<","<<k<<","
                     <<fabs(pose(1,3)*1000-(dir>0?437:517))<<","<<last<<","<<actual<<"\n";
            }
            if(k==count/3)third=last;
            if(k==2*count/3)twoThirds=last;
            if(fabs(last)>fabs(peak))peak=last;
            if(fabs(actual)>fabs(resp))resp=actual;
            peakUnquantized=max(peakUnquantized,fabs(z(raw)));
        }
        printf("%s,%g,%s,%d,%d,%d,%s,%d,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%d\n",
           name,speed,dir>0?"+Y":"-Y",lag[1],lag[2],lag[3],method,count,peakUnquantized,
           third,twoThirds,last,peak,resp,(int)g_cancel_seq.load());
    }
};

int main(int argc,char** argv) {
    assert(argc==5);
    double x=atof(argv[1]),y=atof(argv[2]),dy=atof(argv[3]),speed=atof(argv[4]);
    General_6S arm;
    Motor_Param mp={}; DH_param dh={}; Decare_Para dec={};
    double zero[]={39.702530,142.877884,70.585785,-5.778122,-29.757156,18.001099};
    int direction[]={-1,-1,1,-1,-1,-1};
    for(int j=0;j<6;j++) {
        mp.encoder.singleTurnEncoder[j]=zero[j]; mp.encoder.direction[j]=direction[j];
        mp.encoder.reducRatio[j]=1; mp.encoder.encoderResolution[j]=19; mp.encoder.deviation[j]=0;
    }
    arm.set_param(mp.encoder,mp,dh,dec);
    puts("line,speed_mm_s,direction,j2_lag_ms,j3_lag_ms,j4_lag_ms,method,samples,raw_cmd_max_abs_mm,zcmd_third_mm,zcmd_two_thirds_mm,zcmd_end_mm,zcmd_peak_mm,model_feedback_peak_mm,old_abort");
    ofstream curve("curve.csv");
    curve<<"method,direction,t_ms,nominal_travel_mm,cmd_minus_target_mm,model_minus_target_mm\n"
         <<fixed<<setprecision(7);
    // All speeds, posture, and delays here are offline assumptions, not suggested settings.
    struct Line { const char* name; double x,y0,y1,v; };
    const Line lines[]={{"WTX-I",x,y+dy,y,speed},{"first",x,y+dy,y,30},{"long",140,437,517,30}};
    const int lagCases[][6]={{5,5,5,5,5,5},{5,10,5,5,5,5},{5,25,5,5,5,5},
                             {5,5,25,5,5,5},{75,145,75,77,75,75}};
    for(const Line& l:lines) for(int dir:{-1,1}) {
        const int n=(int)ceil((l.y1-l.y0)/.5);
        VectorXd seed(6);seed<<0,0,90,0,-90,0;
        vector<DrawIkPoint> knots;
        for(int i=0;i<=n;++i) {
            double s=(l.y1-l.y0)*i/n;
            VectorXd pose(6),q(6);pose<<l.x/1000,(dir>0?l.y0+s:l.y1-s)/1000,.288,-M_PI/2,0,-M_PI;
            MatrixXd ref=arm.rpy_2_tr(pose),got;
            arm.calc_inverse_kin(ref,seed,q); arm.calc_forward_kin(q,got);
            assert((got-ref).norm()<1e-6);
            DrawIkPoint pt;pt.cum=s/1000;
            for(int j=0;j<6;++j)pt.q[j]=q[j];
            knots.push_back(pt);seed=q;
        }
        deque<double> nominal;
        assert(buildDrawStrokeTraj(knots,l.v,nominal));
        for(auto& lag:lagCases) {
            Replay old(arm,lag),now(arm,lag);
            bool ok=old.legacy(nominal);
            assert(!ok || old.sent.size()==nominal.size());
            old.report(l.name,l.v,dir,"05c22a3",nominal,curve);
            // Only the planned setpoint sequence is compared. The current controller
            // may stop partway. Neither version of the actual control program is started.
            now.enqueueTraj(nominal);
            now.report(l.name,l.v,dir,"current",nominal,curve);
        }
    }
}
