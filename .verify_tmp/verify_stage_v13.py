# Offline PC only, advance the demo clock by 1 ms per tick. No sockets or live controller.
from pathlib import Path
src=Path('web_control.cpp').read_text(encoding='utf8')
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
static void tick(unsigned us){
    static unsigned cycle=0;
    assert(g_demo_mode.load());
    for(unsigned k=0;k<us;k+=1000){
        ++cycle;
        clockUs+=1000;
        if(injectStale && g_sample_counter.load()>100) { clockUs+=101000; injectStale=false; }
"""+demo)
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
    auto request=[&](int mm,bool allow) {
        httplib::Request req;
        httplib::Response res;
        req.path="/draw/check/y-"+to_string(mm);
        ostringstream o;
        o<<fixed<<setprecision(8)<<"{\"source\":\"demo\",\"revision\":\""<<g_axis.revision<<"\",\"preview_us\":"<<clockUs<<",\"start_joints\":[";
        for(int j=0;j<6;++j) o<<(j?",":"")<<g_robot_status.joint_angles[j];
        o<<"],\"start_xyz\":[";
        for(int j=0;j<3;++j)o<<(j?",":"")<<g_robot_status.tool_position[j];
        o<<"]}";
        req.body=o.str();
        handler(req,res);
        assert(!g_cmd_queue.empty()==allow);
        if(allow){runOne();tick(10000);}
    };
    for(int mm:{5,10,20,40,80}){
        assert(g_axis.maxY==mm);
        if(mm<80)request(mm*2,false);
        request(mm,true);
        assert(g_axis.maxY==min(80,2*mm));
        assert(!g_cancel_seq.load() && !g_check_active);
        const auto &rows=g_last_trace;
        assert(rows.size()>200u*mm && rows.size()<200u*mm+200);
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
            peak=max(peak,fabs(r.dz));
        }
        string csv=drawTraceCsv();
        assert((size_t)count(csv.begin(),csv.end(),'\n')==rows.size()+1);
        assert(peak<0.01 && holds[0]==50 && holds[1]==50);
        printf("PASS single Y=%d mm count=%zu peak=%.6f hold=%d/%d maxY=%d\n",mm,rows.size(),peak,holds[0],holds[1],g_axis.maxY);
    }
    g_axis.expires=clockUs+5000;
    tick(10000);
    request(10,false);
    request(5,true);
    assert(g_axis.maxY==10);
    g_axis.xyz[0]+=.00011;
    tick(10000); assert(g_axis.maxY==5);
    request(5,true);assert(g_axis.maxY==10);
    cancelPendingMotion();tick(10000);assert(g_axis.maxY==5);
    request(10,false);
    injectStale=true;
    request(5,true);
    assert(g_cancel_seq.load() && g_axis.maxY==5 && !g_queue_remaining.load());
    puts("PASS expiry, moved start, cancel and stale sample");
}
"""
Path('.verify_tmp/v13_offline.cpp').write_bytes(src.encode())
