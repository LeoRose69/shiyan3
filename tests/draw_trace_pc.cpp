// PC 离线测试。在空的临时工作目录内运行，仅使用假数据。无需运动线程、相机、EtherCAT 或 HTTP 监听。
#ifndef S5_LOCAL_DEMO
#error This test requires S5_LOCAL_DEMO
#endif
#define main unused_web_control_main
#include "../web_control.cpp"
#undef main
#include <cassert>

static string download(httplib::Response& res) {
    httplib::DataSink sink;
    bool done = false;
    string csv;
    sink.done = [&]() { done = true; };
    sink.write = [&](const char* p, size_t n) {
        assert(n > 0 && n < 128*1024);
        csv.append(p,n);
        return true;
    };
    while (!done) assert(res.content_provider_(csv.size(),0,sink));
    return csv;
}

static string archived() {
    for (int i = 0; i < 3000; ++i) {
        string msg = g_trace_store.status();
        auto n = msg.find("draw_traces/");
        if (n != string::npos) return msg.substr(n);
        if (msg.find("失败")!=string::npos || msg.find("未能归档")!=string::npos) break;
        this_thread::sleep_for(chrono::milliseconds(10));
    }
    cerr << g_trace_store.status() << endl;
    abort();
}

static string contents(const string& path) {
    ifstream f(path,ios::binary);
    assert(f.good());
    return string((istreambuf_iterator<char>(f)),istreambuf_iterator<char>());
}

static void fake(char mode,int count,bool complete) {
    DrawTrace t(mode,1.25,10);
    assert(!g_trace_store.latest());
    DrawReading r = {};
    r.ref[2] = 284.5;
    r.actual[2] = 283.7;
    r.dz = -.8;
    r.stroke = 1;
    for (int i = 0; i < count; ++i) {
        r.k = i+1;
        r.us = 100000LL + 10000LL*i;
        r.phase = (mode == 'D' ? "move" : "hold");
        t.data->append(r);
    }
    t.data->completed = complete;
}

int main(int argc,char** argv) {
    g_demo_mode.store(true);
    g_trace_store.start();
    if (argc == 2 && string(argv[1]) == "fail") {
        ofstream("draw_traces")<<"blocked";
        fake('D',285,false);
        for (int i=0;i<500 && g_trace_store.status().find("未能归档")==string::npos;++i)
            this_thread::sleep_for(chrono::milliseconds(10));
        assert(g_trace_store.status().find("未能归档")!=string::npos);
        httplib::Response res; serveDrawTrace(res);
        auto csv=download(res);
        assert(count(csv.begin(),csv.end(),'\n')==286);
        assert(contents("draw_traces")=="blocked");
        puts("PASS unavailable archive, retained 285 rows for download");
        return 0;
    }
    httplib::Response none; serveDrawTrace(none);assert(none.status==404);
    fake('D',23000,false);
    httplib::Response first; serveDrawTrace(first);
    string a=archived();
    assert(a.find("partial-")!=string::npos);
    fake('D',285,false);
    string b=archived();
    string csv=download(first);
    assert(csv==contents(a) && a!=b);
    assert(count(csv.begin(),csv.end(),'\n')==23001);
    assert(count(csv.begin(),csv.begin()+csv.find('\n'),',')==30);
    assert(csv.find("\nD,0.0000000,1,1,move,")!=string::npos);
    assert(csv.find("\nD,229990.0000000,1,23000,move,")!=string::npos);
    assert(csv.find(",demo\n")!=string::npos);
    auto snapshot=g_trace_store.latest();
    string dup=drawlog::save(*snapshot);
    assert(!dup.empty() && dup!=b && contents(dup)==contents(b));
    puts("PASS 23000 rows, cancellation, two separate archives, concurrent download, collision");
    for(char m : {'X','Y'}) {
        fake(m,16000,true);
        httplib::Response res; serveDrawTrace(res);
        string path=archived(),data=download(res);
        assert(data==contents(path));
        assert(count(data.begin(),data.end(),'\n')==16001);
        assert(count(data.begin(),data.begin()+data.find('\n'),',')==32);
        assert(data.find(",demo,1.2500000,10.0000000\n")!=string::npos);
        assert(path.find(string("complete-draw_trace_")+m+"_10mm_1.25mmps.csv")!=string::npos);
    }
    puts("PASS X/Y 33 columns with requested speed and distance");
    fake('D',250001,true);
    auto tail=g_trace_store.latest();
    assert(tail->truncated && tail->rows.size()==250000);
    assert(tail->rows.front().k==2 && tail->rows.back().k==250001);
    size_t next=0;
    assert(tail->chunk(next).find("\nD,10.0000000,1,2,move,")!=string::npos);
    assert(g_trace_store.status().find("已截断")!=string::npos);
    string path=archived();
    assert(path.find("_tail.csv")!=string::npos);
    ifstream in(path);size_t lines=0;string line,last;
    while(getline(in,line)) { ++lines;last=line; }
    assert(lines==250001 && last.find("D,2500000.0000000,1,250001,move,")==0);
    puts("PASS 250001 samples: kept 250000, original time base, tail label and last row");
    fake('D',0,false);
    assert(!g_trace_store.latest() && g_trace_store.status().find("没有笔内数据")!=string::npos);
    puts("PASS empty run");
}
