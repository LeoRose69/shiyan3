// 纯离线复算工控机路径。没有 EtherCAT、HTTP、上电或运动循环。
// 从 PC web_control.cpp 提取速度规划函数，放入临时 .inc；运动学与工控机已核对哈希。
// Z=288 mm 来自真机日志。姿态、IK 种子与速度为仿真假设，不是实测关节角。
#include <algorithm>
#include <cmath>
#include <cassert>
#include <cstdio>
#include <deque>
#include <vector>
#include <iostream>
#include <fstream>
#include <string>
#include "general_6s.h"
using namespace std;
using namespace Eigen;
#include "ipc_plan.inc"
// 项目 axis.h 声明了析构函数，axis.cpp 未提供定义。只在独立离线测试中补齐。
Axis::~Axis() = default;
int main(int argc,char **argv){
    assert(argc==2);
    General_6S robot;
    Motor_Param mp={}; DH_param dh={}; Decare_Para dec={};
    double zero[]={39.702530,142.877884,70.585785,-5.778122,-29.757156,18.001099};
    int dir[]={-1,-1,1,-1,-1,-1};
    for(int j=0;j<6;++j){
        mp.encoder.singleTurnEncoder[j]=zero[j];mp.encoder.direction[j]=dir[j];
        mp.encoder.reducRatio[j]=1;mp.encoder.encoderResolution[j]=19;mp.encoder.deviation[j]=0;
    }
    robot.set_param(mp.encoder,mp,dh,dec);
    ifstream input(argv[1]); string line; getline(input,line);
    vector<vector<pair<double,double>>> strokes;
    int pts=0; double length=0;
    while(getline(input,line)){
        int id;double x,y;char a[12];
        if(line.empty()||line=="\r")continue;
        assert(sscanf(line.c_str(),"%d,%lf,%lf,%11s",&id,&x,&y,a)==4);
        if(string(a)=="up") continue;
        if(id>(int)strokes.size())strokes.resize(id);
        auto &s=strokes[id-1];
        if(!s.empty())length+=hypot(x-s.back().first,y-s.back().second);
        s.push_back({x,y});pts++;
    }
    printf("segments=%zu pts=%d mm=%.3f first=(%.3f,%.3f)->(%.3f,%.3f)\n",strokes.size(),pts,length,strokes[0].front().first,strokes[0].front().second,strokes[0].back().first,strokes[0].back().second);
    assert(pts==914 && strokes.size()==21);
    VectorXd seed(6); seed<<0,0,90,0,-90,0;
    double zAll=0,zQuant=0,maxStep=0; long count=0;
    for(size_t m=0;m<strokes.size();m++){
        const auto &stroke=strokes[m];
        vector<DrawIkPoint> path;
        double dist=0;
        auto knot=[&](double x,double y){
            VectorXd pose(6),q(6);pose<<x/1000,y/1000,.288,-M_PI/2,0,-M_PI;
            MatrixXd target=robot.rpy_2_tr(pose),back;
            robot.calc_inverse_kin(target,seed,q); robot.calc_forward_kin(q,back);
            assert((target-back).norm()<1e-6);
            DrawIkPoint v;v.cum=dist/1000;
            for(int j=0;j<6;++j)v.q[j]=q[j];
            path.push_back(v);seed=q;
        };
        knot(stroke[0].first,stroke[0].second);
        for(size_t i=1;i<stroke.size();++i){
            double x=stroke[i-1].first,y=stroke[i-1].second;
            double dx=stroke[i].first-x,dy=stroke[i].second-y,L=hypot(dx,dy);
            if(L<1e-9)continue;
            int n=(int)ceil(L/.5);
            for(int k=1;k<=n;++k){dist+=L/n;knot(x+dx*k/n,y+dy*k/n);}
        }
        deque<double> plan;
        assert(buildDrawStrokeTraj(path,30,plan));
        double peak=0,quant=0;
        for(size_t k=0;k<plan.size()/6;++k){
            VectorXd q(6),qc(6);MatrixXd T,Tc;
            for(int j=0;j<6;++j){
                q[j]=plan[k*6+j];int inc;
                robot.angleToInc(q[j],inc,j);robot.incToAngle(inc,qc[j],j);
                if(k)maxStep=max(maxStep,fabs(q[j]-plan[(k-1)*6+j]));
            }
            robot.calc_forward_kin(q,T);robot.calc_forward_kin(qc,Tc);
            double y=T(1,3)*1000,z=T(2,3)*1000;
            peak=max(peak,fabs(z-288));quant=max(quant,fabs(Tc(2,3)*1000-288));count++;
            if(m==0&&(k==5||k==105||k==205)){
                printf("k=%zu Xcmd=%.5f Ycmd=%.5f Zcmd=%.6f\n",k+1,T(0,3)*1000,y,z);
                if(k==205){
                    printf("qdeg and dZ mm/deg:");
                    for(int j=0;j<6;++j){
                        VectorXd t=q;t[j]+=.0001;
                        MatrixXd A;robot.calc_forward_kin(t,A);
                        printf(" J%d=%.3f (%+.3f)",j+1,q[j],(A(2,3)-T(2,3))*1e7);
                    }
                    puts("");
                }
            }
        }
        if(m==0)printf("first segment max|dz|=%.8f mm quantized=%.8f mm\n",peak,quant);
        zAll=max(zAll,peak);zQuant=max(zQuant,quant);
    }
    printf("all pen segments count=%ld max|dz|=%.8f mm quantized=%.8f mm maxStep=%.7f deg/sample\n",count,zAll,zQuant,maxStep);
    assert(maxStep<=.05 && zAll<.001 && zQuant<.03);
}
