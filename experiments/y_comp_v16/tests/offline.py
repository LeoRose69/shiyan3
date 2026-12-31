# Offline PC only, advance the demo clock by 1 ms per tick. No sockets or live controller.
from pathlib import Path
src=Path('experiments/y_comp_v16/web_control.cpp').read_text(encoding='utf8')
def cut(a,b,s):
    global src
    i=src.index(a)
    j=src.index(b,i)
    src=src[:i]+s+src[j:]
cut('static long long steadyUs()', '// 与反馈快照', """
static long long clockUs=200000000;
static long long steadyUs(){return clockUs;}
static bool drawBusReady(const RobotStatus& s);
""")
i=src.index('        // ---------- 演示模式')
j=src.index('            continue;', i)
demo=src[i:j]+"""
        }
    }
}
"""
cut('void cyclic_task() {','        // ---------- 真机模式',"""
static bool injectStale=false;
static long faultAt=-1;
static double faultMm=0;
static void tick(unsigned us){
    static unsigned cycle=0;
    assert(g_demo_mode.load());
    for(unsigned k=0;k<us;k+=1000){
        ++cycle;
        clockUs+=1000;
        if(injectStale && g_sample_counter.load()>100) { clockUs+=101000; injectStale=false; }
"""+demo.replace("publishStatus(g_queue_remaining.load() > 0);","""{
    publishStatus(g_queue_remaining.load() > 0);
    if(faultAt>=0 && g_sample_counter.load()>=faultAt){
        faultAt=-1;
        double *q=g_robot_status.joint_angles, p[3],u[3],a[3];
        assert(calcToolPose(q,p,a));q[1]+=.001;
        assert(calcToolPose(q,u,a));q[1]-=.001;
        q[1]+=.001*faultMm/((u[2]-p[2])*1000.);
    }
}"""))
cut('        // ---------- 真机模式','void setup_robot_params()',"\n")
src=src.replace('usleep(2000);','tick(2000);')
src=src.replace('void motion_thread() {\n    while (true) {','void runOne() {\n    for(int k=0;k<1;++k) {')
i=src.index('    svr.Post(R"(/draw/check/')
a=src.index('[](const httplib::Request& req, httplib::Response& res) {',i)
b=src.index('\n    });',a)
handler=src[a:b]+'\n    };'
src=src[:src.index('void http_server_thread(')]
src='#if !defined(S5_LOCAL_DEMO) || !defined(_WIN32)\n#error PC ONLY\n#endif\n#include <cassert>\n'+src
src+="""
int main() {
    g_demo_mode.store(true);
    g_general_6s = new General_6S();
    setup_robot_params();
    double q[6]={59.996,.332,82.706,6.961,-89.999,.002};
    int inc[6];
    for(int j=0;j<6;++j) g_general_6s->angleToInc(q[j],inc[j],j);
    g_general_6s->set_act_inc(inc);
    PowerStatus.store(true);
    tick(10000);
    auto handler="""+handler+r"""
    auto request=[&](int mm,bool allow,int bad=0,double speed=1,bool comp=false) {
        httplib::Request req;
        httplib::Response res;
        req.path=string("/draw/check/v16/")+(comp?"B/":"A/")+(bad==13?"x-":"y-")+to_string(mm);
        ostringstream o;
        o<<fixed<<setprecision(8)<<"{\"source\":\"demo\",\"revision\":\""<<(g_check_revision-(bad==1))<<"\",\"preview_us\":"<<(clockUs-(bad==2?61000000:0))<<",\"preview_axis\":\""<<(bad==3?"X":"Y")<<"\",\"preview_mm\":"<<(mm+(bad==4))<<",\"start_joints\":[";
        for(int j=0;j<6;++j) o<<(j?",":"")<<(g_robot_status.joint_angles[j]+(bad==5?0.07:0));
        o<<"],\"start_xyz\":[";
        for(int j=0;j<3;++j)o<<(j?",":"")<<(g_robot_status.tool_position[j]+(bad==6?.0002:0));
        o<<"]}";
        req.body=o.str();
        if (bad!=7) {
            ostringstream opt;
            opt << ",\"preview_speed_mm_s\":" << speed;
            if (bad==8) opt << ",\"preview_speed_mm_s\":1.25";
            if (bad==9) opt << "abc";
            req.body.insert(req.body.size()-1,opt.str());
        }
        if(bad!=10){
            string group=comp ? "B":"A";
            if(bad==11)group="A";
            string opt=",\"preview_group\":\""+group+"\"";
            if(bad==12)opt+=opt;
            req.body.insert(req.body.size()-1,opt);
        }
        if(bad==13)req.body.replace(req.body.find("\"Y\""),3,"\"X\"");
        handler(req,res);
        assert(!g_cmd_queue.empty()==allow);
        if(allow){
            auto token=g_check_revision; runOne();tick(10000);
            if(!g_cancel_seq.load()){
                assert(token==g_check_revision);
                httplib::Response again; handler(req,again); assert(g_cmd_queue.empty());
            }
        }
    };
    for(int bad=1;bad<=9;bad++){request(80,false,bad);request(10,false,bad,1,true);}
    for(int bad=10;bad<=12;bad++) request(10,false,bad,1,true);
    for(int mm:{5,20,40,80}) request(mm,false,0,1,true);
    request(5,false,13,1,true);
    request(10,false,0,3,true);
    g_robot_status.joint_angles[3]+=2;request(10,false,0,1,true);g_robot_status.joint_angles[3]-=2;
    request(5,true,13);
    assert(g_trace_info.mode=='X' && !g_trace_info.compensated);
    for (double speed:{-1.,0.,0.5,1.1,2.01,5.,30.}) request(10,false,0,speed);
    puts("PASS speed, revision, expiry, direction, distance, joint and XYZ guards");
    for(double speed:{1.,1.25,1.5,2.}) for(int mm:{80,10,40,5,20}){
        request(mm,true,0,speed);

        assert(!g_cancel_seq.load() && !g_check_active);
        const auto &rows=g_last_trace;
        assert(rows.size()>200.*mm/speed && rows.size()<200.*mm/speed+200);
        assert(rows.front().k<=10 && rows.front().stroke==1 && rows.back().stroke==2);
        double peak=0,y0=rows.front().ref[1];
        long long prev=0;int holds[2]={};
        for(auto &r:rows){
            assert(r.us>prev);prev=r.us;
            if(string(r.phase)=="hold"){
                holds[r.stroke-1]++;
                assert(fabs(r.ref[1]-y0-(r.stroke==1?mm:0))<0.002);
            }
            assert(fabs(r.ref[2]-rows.front().ref[2])<.001);
            assert(r.pathDz==r.dz && equal(r.command,r.command+6,r.originalQ));
            peak=max(peak,fabs(r.dz));
        }
        string filename;
        string csv=drawTraceCsv(&filename);
        ostringstream expected;
        expected<<"draw_trace_Y_"<<mm<<"mm_"<<speed<<"mmps_A_v16.csv";
        assert(filename==expected.str());
        if(mm==10){
            ostringstream fn;fn<<".verify_tmp/v16_A_"<<speed<<".csv";
            ofstream(fn.str())<<csv;
        }
        assert(csv.find(",source,requested_speed_mm_s,check_distance_mm,experiment,Xpath_mm")!=string::npos);
        ostringstream tag;
        tag<<fixed<<setprecision(7)<<",demo,"<<speed<<","<<(double)mm<<",A,";
        assert(csv.find(tag.str())!=string::npos);
        double duration=(rows.back().us-rows.front().us)/1e6;
        assert(fabs(duration-2.*mm/speed-1.32)<.06);
        for(size_t leg:{1,2}) {
            const DrawReading *a=nullptr,*b=nullptr;
            for(const auto& r: rows) {
                double dy=r.ref[1]-y0;
                if(r.stroke==leg && dy>mm*.2 && dy<mm*.8) {
                    if(!a)a=&r;
                    b=&r;
                }
            }
            assert(a && b && b->us>a->us);
            double actualSpeed=1e6*fabs(b->ref[1]-a->ref[1])/(b->us-a->us);
            assert(fabs(actualSpeed-speed)<.01);
        }
        assert((size_t)count(csv.begin(),csv.end(),'\n')==rows.size()+1);
        assert(peak<0.01 && holds[0]==50 && holds[1]==50);
        printf("PASS Y=%d mm speed=%g count=%zu peak=%.6f hold=%d/%d\n",mm,speed,rows.size(),peak,holds[0],holds[1]);
    }
    for(double speed:{1.,1.25,1.5,2.}){
        request(10,true,0,speed,true);
        if(g_last_trace.empty() || !g_trace_info.compensated || g_cancel_seq.load()){
            cerr<<"B failed "<<g_robot_status.last_error<<endl;
            assert(false);
        }
        double shifts[2]={};
        int holds[2]={};
        for(auto &r:g_last_trace){
            auto j=r.stroke-1;
            assert(j<2);
            double z=r.ref[2]-r.original[2];
            assert((j==0 ? -z : z)>=-1e-7 && fabs(z)<=.06);
            assert(fabs(r.pathDz-r.dz-z)<1e-8 && fabs(r.dz)<.01);
            for(int k:{0,3,4,5})assert(r.originalQ[k]==r.command[k]);
            if(string(r.phase)=="hold"){
                holds[j]++;assert(z==0 && equal(r.command,r.command+6,r.originalQ));
            }
            shifts[j]=max(shifts[j],fabs(z));
        }
        string filename;
        string data=drawTraceCsv(&filename);
        assert(filename.find("_B_v16.csv")!=string::npos && data.find(",B,")!=string::npos);
        ostringstream fn;fn<<".verify_tmp/v16_B_"<<speed<<".csv";
        ofstream(fn.str())<<data;
        assert(holds[0]==50 && holds[1]==50 && shifts[0]>.05 && shifts[1]>.05);
        printf("PASS B speed=%g shift=%.6f/%.6f mm, 2 holds and raw columns\n",speed,shifts[0],shifts[1]);
    }
    // 去程 B 组将指令降约 0.06 mm。分别注入仅原路径越限、仅指令跟随越限。
    for (double dz:{-.47,.53}){
        g_general_6s->set_act_inc(inc);tick(20000);
        faultAt=g_sample_counter.load()+1000; faultMm=dz;
        request(10,true,0,1,true);
        bool found=false;
        for(const auto& r:g_last_trace){
            assert(r.stroke==1);
            if(string(r.phase)=="trip"){
                found=true;
                assert((fabs(r.dz)>.5)==(dz>0));
                assert((fabs(r.pathDz)>.5)==(dz<0));
                printf("PASS independent STOP follow=%+.5f path=%+.5f mm\n",r.dz,r.pathDz);
            }
        }
        assert(found && g_cancel_seq.load() && !g_queue_remaining.load() && g_pending_traj.empty());
        assert(string(g_last_trace.back().phase)=="after_stop");
        tick(20000);
    }
    g_general_6s->set_act_inc(inc);tick(20000);
    cancelPendingMotion(); tick(10000);
    request(20,false,1);
    injectStale=true;
    request(10,true,0,1,true);
    assert(g_cancel_seq.load() && !g_queue_remaining.load());
    puts("PASS one-time preview, stop invalidation and stale feedback");
}
"""
Path('.verify_tmp/v16_offline.cpp').write_bytes(src.encode())
