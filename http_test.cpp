/*
 * 最小 HTTP 测试程序 (不碰机械臂/EtherCAT)
 * 目的: 验证 PC 浏览器能否访问工控机上的 HTTP 服务
 *
 * 编译 (在工控机上):
 *   g++ -std=c++11 -O2 -pthread -I. http_test.cpp -o http_test.out
 *
 * 运行:
 *   ./http_test.out          <- 普通用户就行, 不需要 sudo
 *
 * 测试:
 *   工控机本机:  curl http://localhost:8080/hello
 *   工控机本机:  浏览器打开 http://localhost:8080/
 *   PC 浏览器:   http://<工控机IP>:8080/
 */

#include "httplib.h"
#include <iostream>
#include <ctime>

using namespace std;

int main() {
    httplib::Server svr;

    // 接口 1: 纯文本, 最简单的连通性测试
    svr.Get("/hello", [](const httplib::Request& req, httplib::Response& res) {
        cout << "[收到请求] /hello  来自: " << req.remote_addr << endl;
        res.set_content("Hello from 工控机! HTTP 通信正常.\n", "text/plain; charset=utf-8");
    });

    // 接口 2: 返回 JSON, 模拟将来的 /status (带一个会变的数字, 证明不是缓存)
    svr.Get("/status", [](const httplib::Request& req, httplib::Response& res) {
        cout << "[收到请求] /status 来自: " << req.remote_addr << endl;
        char json[256];
        snprintf(json, sizeof(json),
            "{\"msg\":\"ok\",\"server_time\":%ld,\"fake_angle\":%.2f}",
            (long)time(nullptr),
            (double)(time(nullptr) % 360));   // 假装是个角度, 每秒都在变
        res.set_content(json, "application/json");
    });

    // 接口 3: 根路径返回一个最简单的网页, 浏览器直接能看
    svr.Get("/", [](const httplib::Request& req, httplib::Response& res) {
        cout << "[收到请求] /      来自: " << req.remote_addr << endl;
        const char* html =
            "<!doctype html><html><head><meta charset='utf-8'>"
            "<title>HTTP 测试</title></head><body style='font-family:sans-serif'>"
            "<h1>工控机 HTTP 服务正常!</h1>"
            "<p id='t'>正在读取 /status ...</p>"
            "<script>"
            "setInterval(function(){"
            "  fetch('/status').then(r=>r.json()).then(d=>{"
            "    document.getElementById('t').innerText="
            "      '服务器时间: '+d.server_time+'  假角度: '+d.fake_angle;"
            "  });"
            "}, 1000);"
            "</script></body></html>";
        res.set_content(html, "text/html; charset=utf-8");
    });

    cout << "=== HTTP 测试服务器 ===" << endl;
    cout << "监听: 0.0.0.0:8080 (所有网卡, 外部可访问)" << endl;
    cout << "本机测试: curl http://localhost:8080/hello" << endl;
    cout << "PC 浏览器: http://<工控机IP>:8080/" << endl;
    cout << "按 Ctrl+C 停止" << endl;

    // 监听所有网卡的 8080 端口 (不是 127.0.0.1, 否则外部连不上)
    if (!svr.listen("0.0.0.0", 8080)) {
        cerr << "[错误] 监听失败! 端口 8080 可能被占用?" << endl;
        return 1;
    }
    return 0;
}
