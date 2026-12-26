#include "webui.h"

#include <arpa/inet.h>
#include <dirent.h>
#include <ifaddrs.h>
#include <limits.h>
#include <netinet/in.h>
#include <signal.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std;
using namespace Eigen;

extern General_6S* g_general_6s;
extern bool PowerStatus;
extern bool NeedPowerOn;
extern bool NeedPowerOff;
extern int flag[8];
extern int flag2;

namespace {

std::mutex g_api_mtx;

// 安全格式化浮点数，防止 NaN/Inf 破坏 JSON
string fmt_num(double v, int prec = 6)
{
    if (!std::isfinite(v)) {
        return "0.0";
    }
    if (std::fabs(v) < 1e-12) {
        v = 0.0;
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

// 转义 JSON 字符串
string json_escape(const string& s)
{
    std::ostringstream oss;
    for (size_t i = 0; i < s.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        switch (c) {
        case '"':  oss << "\\\""; break;
        case '\\': oss << "\\\\"; break;
        case '\n': oss << "\\n";  break;
        case '\r': oss << "\\r";  break;
        case '\t': oss << "\\t";  break;
        default:
            if (c < 0x20) {
                oss << " ";
            } else {
                oss << static_cast<char>(c);
            }
            break;
        }
    }
    return oss.str();
}

// 轻量 JSON 数值字段解析（用于扁平请求体，如 {"j1": 10.5, ...}）
bool json_get_double(const string& json, const string& key, double& out_val)
{
    string pattern = "\"" + key + "\"";
    size_t pos = 0;
    while (true) {
        pos = json.find(pattern, pos);
        if (pos == string::npos) {
            return false;
        }
        size_t after = pos + pattern.size();
        while (after < json.size() && std::isspace(static_cast<unsigned char>(json[after]))) {
            ++after;
        }
        if (after < json.size() && json[after] == ':') {
            ++after;
            while (after < json.size() && std::isspace(static_cast<unsigned char>(json[after]))) {
                ++after;
            }
            if (after >= json.size()) {
                return false;
            }
            const char* start_ptr = json.c_str() + after;
            char* end_ptr = nullptr;
            double val = std::strtod(start_ptr, &end_ptr);
            if (end_ptr == start_ptr || !std::isfinite(val)) {
                return false;
            }
            out_val = val;
            return true;
        }
        pos += pattern.size();
    }
}

double json_get_double_or(const string& json, const string& key, double default_val)
{
    double v = default_val;
    if (json_get_double(json, key, v)) {
        return v;
    }
    return default_val;
}

// 校验插补生成的关节轨迹连续性（不改动插补算法本身，仅在下发伺服前拦截突变）
bool validate_trajectory(const std::deque<double>& traj,
                         const VectorXd& origin_acs,
                         double max_step_deg,
                         string& err_msg)
{
    if (traj.empty()) {
        err_msg = "插补生成的轨迹为空（目标点可能不可达、距离过小或速度参数无效）";
        return false;
    }
    if (traj.size() % 6 != 0) {
        err_msg = "插补轨迹维度异常（非6的整数倍）";
        return false;
    }

    size_t num_frames = traj.size() / 6;
    double prev[6];
    for (int j = 0; j < 6; ++j) {
        prev[j] = origin_acs[j];
    }

    for (size_t k = 0; k < num_frames; ++k) {
        for (int j = 0; j < 6; ++j) {
            double cur = traj[k * 6 + j];
            if (!std::isfinite(cur)) {
                err_msg = "插补轨迹包含非法数值 (NaN/Inf)，已拦截下发";
                return false;
            }
            double step = std::fabs(cur - prev[j]);
            if (step > max_step_deg) {
                std::ostringstream oss;
                oss << "轨迹安全拦截：第 " << (j + 1) << " 轴在第 " << k
                    << " 步出现单周期(1ms)跳变 " << fmt_num(step, 3)
                    << "°（阈值 " << fmt_num(max_step_deg, 1)
                    << "°），路径可能经过奇异点或 ±180° 翻转区";
                err_msg = oss.str();
                return false;
            }
            prev[j] = cur;
        }
    }
    return true;
}

// 校验逆解结果是否真正到达目标位姿（因为 calc_inverse_kin 无解时会静默返回 posLast）
bool verify_ik_solution(const VectorXd& sol_acs,
                        const MatrixXd& goal_tr,
                        double pos_tol_m,
                        double rot_tol,
                        double& out_pos_err)
{
    MatrixXd check_tr;
    g_general_6s->calc_forward_kin(sol_acs, check_tr);
    Vector3d p_goal = goal_tr.block<3, 1>(0, 3);
    Vector3d p_check = check_tr.block<3, 1>(0, 3);
    out_pos_err = (p_check - p_goal).norm();
    double rot_err = (check_tr.block<3, 3>(0, 0) - goal_tr.block<3, 3>(0, 0)).norm();
    return (out_pos_err <= pos_tol_m) && (rot_err <= rot_tol);
}

// 内置单页示教器 Web UI（零外部 CDN 依赖，工控机离线局域网可直接秒开）
const char* get_embedded_html()
{
    static const char* kHtml =
R"WEBUI1(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>ESTUN 6轴机械臂示教与运动控制台</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --panel-alt: #263449;
    --border: #334155;
    --text: #f1f5f9;
    --muted: #94a3b8;
    --primary: #3b82f6;
    --primary-hover: #2563eb;
    --emerald: #10b981;
    --emerald-hover: #059669;
    --amber: #f59e0b;
    --danger: #ef4444;
    --danger-hover: #dc2626;
    --mono: "JetBrains Mono", "Consolas", "SFMono-Regular", monospace;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
    background: var(--bg);
    color: var(--text);
    line-height: 1.45;
    padding: 14px 18px 24px;
  }
  .topbar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 12px 18px;
    margin-bottom: 14px;
    box-shadow: 0 4px 16px rgba(0,0,0,0.25);
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 10px;
  }
  .brand-dot {
    width: 12px;
    height: 12px;
    border-radius: 50%;
    background: var(--primary);
    box-shadow: 0 0 10px var(--primary);
  }
  .brand h1 {
    font-size: 18px;
    font-weight: 700;
    letter-spacing: 0.4px;
  }
  .status-group {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 10px;
  }
  .badge {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-size: 13px;
    font-weight: 600;
    padding: 6px 11px;
    border-radius: 8px;
    background: var(--panel-alt);
    border: 1px solid var(--border);
  }
  .dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--muted);
  }
  .dot.ok { background: var(--emerald); box-shadow: 0 0 8px var(--emerald); }
  .dot.warn { background: var(--amber); box-shadow: 0 0 8px var(--amber); }
  .dot.err { background: var(--danger); box-shadow: 0 0 8px var(--danger); }

  button {
    cursor: pointer;
    border: none;
    border-radius: 8px;
    font-size: 13px;
    font-weight: 600;
    padding: 8px 13px;
    color: #fff;
    background: var(--panel-alt);
    border: 1px solid var(--border);
    transition: all 0.14s ease;
  }
  button:hover:not(:disabled) { filter: brightness(1.1); }
  button:active:not(:disabled) { transform: translateY(1px); }
  button:disabled { opacity: 0.48; cursor: not-allowed; }
  .btn-primary { background: var(--primary); border-color: var(--primary); }
  .btn-primary:hover:not(:disabled) { background: var(--primary-hover); }
  .btn-emerald { background: var(--emerald); border-color: var(--emerald); }
  .btn-emerald:hover:not(:disabled) { background: var(--emerald-hover); }
  .btn-amber { background: #d97706; border-color: #f59e0b; }
  .btn-stop {
    background: var(--danger);
    border-color: #f87171;
    font-size: 14px;
    font-weight: 700;
    padding: 8px 18px;
    box-shadow: 0 0 12px rgba(239,68,68,0.45);
  }
  .btn-stop:hover:not(:disabled) { background: var(--danger-hover); }
  .btn-sm { padding: 5px 9px; font-size: 12px; }

  .layout {
    display: grid;
    grid-template-columns: 335px minmax(410px, 1.05fr) minmax(560px, 1.3fr);
    gap: 14px;
    align-items: stretch;
  }
  @media (max-width: 1520px) {
    .layout {
      grid-template-columns: 350px 1fr;
    }
    .control-grid {
      grid-column: 1 / -1;
    }
  }
  @media (max-width: 980px) {
    .layout { grid-template-columns: 1fr; }
  }
  .control-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 14px;
  }
  @media (max-width: 820px) {
    .control-grid { grid-template-columns: 1fr; }
  }
  .viewer-card {
    position: relative;
    min-height: 540px;
  }
  .viewer-wrap {
    position: relative;
    flex: 1;
    min-height: 465px;
    background: radial-gradient(circle at 50% 35%, #1e293b 0%, #090d16 100%);
    border: 1px solid var(--border);
    border-radius: 10px;
    overflow: hidden;
  }
  #robotCanvas {
    width: 100%;
    height: 100%;
    display: block;
    cursor: grab;
  }
  #robotCanvas:active {
    cursor: grabbing;
  }
  .viewer-overlay-top {
    position: absolute;
    top: 8px;
    left: 8px;
    right: 8px;
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    gap: 6px;
    pointer-events: none;
  }
  .viewer-btn-group {
    display: flex;
    flex-wrap: wrap;
    gap: 5px;
    pointer-events: auto;
  }
  .v-btn {
    padding: 4px 8px;
    font-size: 11px;
    border-radius: 6px;
    background: rgba(15, 23, 42, 0.82);
    border: 1px solid rgba(148, 163, 184, 0.3);
    color: #e2e8f0;
    backdrop-filter: blur(4px);
  }
  .v-btn.active {
    background: rgba(59, 130, 246, 0.85);
    border-color: #60a5fa;
    color: #fff;
  }
  .viewer-overlay-bottom {
    position: absolute;
    bottom: 8px;
    left: 10px;
    right: 10px;
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    font-size: 11px;
    color: #94a3b8;
    pointer-events: none;
    background: rgba(9, 13, 22, 0.68);
    padding: 5px 9px;
    border-radius: 6px;
    border: 1px solid rgba(51, 65, 85, 0.6);
  }
  .legend-dot {
    display: inline-block;
    width: 8px;
    height: 8px;
    border-radius: 50%;
    margin-right: 4px;
    vertical-align: middle;
  }
  .viewer-loading {
    position: absolute;
    inset: 0;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 10px;
    background: rgba(9, 14, 26, 0.78);
    font-size: 13px;
    color: #cbd5e1;
    z-index: 5;
  }
  .progress-track {
    width: 200px;
    height: 6px;
    background: #1e293b;
    border-radius: 4px;
    overflow: hidden;
  }
  .progress-bar {
    height: 100%;
    width: 0%;
    background: var(--primary);
    transition: width 0.15s ease;
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 15px 16px;
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .card-header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    border-bottom: 1px solid var(--border);
    padding-bottom: 9px;
  }
  .card-title {
    font-size: 15px;
    font-weight: 700;
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .unit-tag {
    font-size: 11px;
    font-weight: 600;
    color: #93c5fd;
    background: rgba(59,130,246,0.16);
    border: 1px solid rgba(59,130,246,0.35);
    padding: 2px 7px;
    border-radius: 6px;
  }

  .readout-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .readout-item {
    background: rgba(15,23,42,0.65);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 10px;
  }
  .readout-label {
    font-size: 12px;
    color: var(--muted);
    display: flex;
    justify-content: space-between;
  }
  .readout-val {
    font-family: var(--mono);
    font-size: 17px;
    font-weight: 700;
    color: #f8fafc;
    margin-top: 2px;
  }
  .readout-sub {
    font-family: var(--mono);
    font-size: 11px;
    color: #64748b;
    margin-top: 1px;
  }

  .toolbar {
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    align-items: center;
  }
  .step-bar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 5px;
    font-size: 12px;
    color: var(--muted);
    background: rgba(15,23,42,0.5);
    padding: 6px 9px;
    border-radius: 8px;
    border: 1px solid var(--border);
  }
  .step-chip {
    padding: 3px 8px;
    font-size: 12px;
    border-radius: 6px;
    background: var(--panel-alt);
    color: var(--muted);
  }
  .step-chip.active {
    background: var(--primary);
    border-color: var(--primary);
    color: #fff;
  }

  .input-rows {
    display: flex;
    flex-direction: column;
    gap: 7px;
  }
  .input-row {
    display: grid;
    grid-template-columns: 92px 34px 1fr 34px 74px;
    gap: 6px;
    align-items: center;
  }
  .axis-name {
    font-size: 13px;
    font-weight: 600;
    color: #cbd5e1;
  }
  .axis-name small {
    color: var(--muted);
    font-weight: 400;
    font-size: 11px;
  }
  input[type="number"] {
    width: 100%;
    background: #0b1220;
    color: #f8fafc;
    border: 1px solid var(--border);
    border-radius: 7px;
    padding: 6px 9px;
    font-family: var(--mono);
    font-size: 14px;
    outline: none;
  }
  input[type="number"]:focus {
    border-color: var(--primary);
    box-shadow: 0 0 0 2px rgba(59,130,246,0.25);
  }
  .nudge-btn {
    padding: 6px 0;
    font-family: var(--mono);
    font-size: 14px;
    text-align: center;
  }
  .delta-tag {
    font-family: var(--mono);
    font-size: 11px;
    text-align: right;
    color: var(--muted);
  }
  .delta-tag.changed { color: #fbbf24; }

  .params-box {
    background: rgba(15,23,42,0.5);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 9px 10px;
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 8px;
  }
  .param-field label {
    display: block;
    font-size: 11px;
    color: var(--muted);
    margin-bottom: 3px;
  }
  .param-field input {
    padding: 5px 7px;
    font-size: 13px;
  }

  .action-group {
    display: flex;
    flex-direction: column;
    gap: 8px;
    margin-top: auto;
  }
  .action-main {
    padding: 11px 14px;
    font-size: 14px;
    font-weight: 700;
  }
  .action-sub-row {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }

  .log-card {
    margin-top: 14px;
  }
  .log-box {
    background: #090e1a;
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 9px 12px;
    height: 145px;
    overflow-y: auto;
    font-family: var(--mono);
    font-size: 12px;
    display: flex;
    flex-direction: column;
    gap: 4px;
  }
  .log-line { color: #cbd5e1; }
  .log-line.ok { color: #34d399; }
  .log-line.err { color: #f87171; }
  .log-line.warn { color: #fbbf24; }
  .slave-strip {
    display: flex;
    gap: 4px;
    flex-wrap: wrap;
    font-family: var(--mono);
    font-size: 11px;
  }
  .slave-pill {
    padding: 2px 6px;
    border-radius: 4px;
    background: #1e293b;
    border: 1px solid var(--border);
    color: var(--muted);
  }
  .slave-pill.op {
    background: rgba(16,185,129,0.16);
    border-color: rgba(16,185,129,0.45);
    color: #34d399;
  }
</style>
</head>
<body>
)WEBUI1"
R"WEBUI2(
  <div class="topbar">
    <div class="brand">
      <div class="brand-dot"></div>
      <h1>ESTUN 6轴机械臂示教与运动控制台</h1>
    </div>
    <div class="status-group">
      <div class="badge"><span id="connDot" class="dot"></span><span id="connText">连接中...</span></div>
      <div class="badge" title="EtherCAT 8个从站在线状态"><span id="ecDot" class="dot"></span><span id="ecText">从站: --/8</span></div>
      <div class="badge"><span id="pwrDot" class="dot"></span><span id="pwrText">使能: 未知</span></div>
      <div class="badge"><span id="motDot" class="dot"></span><span id="motText">状态: --</span></div>
      <button id="btnPowerOn" class="btn-amber" onclick="requestPowerOn()">伺服上使能</button>
      <button id="btnStop" class="btn-stop" onclick="stopMotion()">立即停止 (STOP)</button>
    </div>
  </div>

  <div class="layout">
    <!-- 左侧：实时读取当前关节角与笛卡尔位姿 -->
    <div class="card">
      <div class="card-header">
        <div class="card-title">实时状态监控 <span class="unit-tag">10Hz 刷新</span></div>
        <button class="btn-sm btn-primary" onclick="syncAllFromCurrent()">全部同步至目标框 →</button>
      </div>

      <div style="font-size:13px;font-weight:700;color:#93c5fd;">当前关节角度 (ACS, 单位: °)</div>
      <div class="readout-grid" id="curJointsGrid"></div>

      <div style="font-size:13px;font-weight:700;color:#6ee7b7;margin-top:4px;">当前末端笛卡尔位姿 (MCS, 基坐标系 {0})</div>
      <div class="readout-grid" id="curCartGrid"></div>

      <div style="margin-top:4px;">
        <div style="font-size:11px;color:var(--muted);margin-bottom:4px;">EtherCAT 从站状态 (0:MSC, 1~6:J1~J6伺服, 7:夹爪)</div>
        <div class="slave-strip" id="slaveStrip"></div>
      </div>
    </div>

    <!-- 中间：基于 URDF + STL 的机器人实时 3D 位置画面 -->
    <div class="card viewer-card">
      <div class="card-header">
        <div class="card-title">机器人实时 3D 画面 <span class="unit-tag">S5-90 Eco URDF</span></div>
        <span style="font-size:11px;color:var(--muted);" id="urdfModelTag">模型加载中...</span>
      </div>
      <div class="viewer-wrap" id="viewerWrap">
        <canvas id="robotCanvas"></canvas>
        <div class="viewer-overlay-top">
          <div class="viewer-btn-group">
            <button class="v-btn" onclick="setCamPreset('iso')">默认 3D</button>
            <button class="v-btn" onclick="setCamPreset('drawing')">图纸正视</button>
            <button class="v-btn" onclick="setCamPreset('side')">侧视图</button>
            <button class="v-btn" onclick="setCamPreset('top')">俯视图</button>
          </div>
          <div class="viewer-btn-group">
            <button class="v-btn active" id="btnToggleGhost" onclick="toggleViewerOpt('ghost', this)">目标虚影</button>
            <button class="v-btn active" id="btnToggleTrail" onclick="toggleViewerOpt('trail', this)">末端轨迹</button>
            <button class="v-btn active" id="btnToggleAxes" onclick="toggleViewerOpt('axes', this)">坐标轴</button>
            <button class="v-btn" onclick="clearTcpTrail()">清空轨迹</button>
          </div>
        </div>
        <div class="viewer-loading" id="viewerLoading">
          <div id="viewerLoadingText">正在加载 URDF 与 STL 网格模型...</div>
          <div class="progress-track"><div class="progress-bar" id="viewerProgressBar"></div></div>
        </div>
        <div class="viewer-overlay-bottom">
          <span>鼠标左键旋转 · 右键平移 · 滚轮缩放</span>
          <span>
            <i class="legend-dot" style="background:#e2e8f0;"></i>实时真机
            <i class="legend-dot" style="background:#38bdf8;margin-left:8px;"></i>目标预览
            <i class="legend-dot" style="background:#10b981;margin-left:8px;"></i>TCP轨迹
          </span>
        </div>
      </div>
    </div>

    <!-- 右侧：目标关节角 & 目标笛卡尔位姿输入与插补执行 -->
    <div class="control-grid">
      <!-- 面板 1：目标关节角度输入 -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">目标关节角度控制 <span class="unit-tag">单位: °</span></div>
        </div>

        <div class="toolbar">
          <button class="btn-sm" onclick="fillJointsFromCurrent()">填入当前关节角</button>
          <button class="btn-sm" onclick="fillJointPreset([0,0,90,0,-90,0], '工作Home位')">填入 Home (0,0,90,0,-90,0)</button>
          <button class="btn-sm" onclick="fillJointPreset([0,0,0,0,0,0], '图纸竖直零位')">填入零位 (全0)</button>
        </div>

        <div class="step-bar">
          <span>点动增减步长:</span>
          <button class="step-chip" onclick="setJointStep(0.5, this)">0.5°</button>
          <button class="step-chip" onclick="setJointStep(1, this)">1°</button>
          <button class="step-chip active" onclick="setJointStep(5, this)">5°</button>
          <button class="step-chip" onclick="setJointStep(10, this)">10°</button>
        </div>

        <div class="input-rows" id="targetJointRows"></div>

        <div class="params-box">
          <div class="param-field">
            <label>速度百分比(%)</label>
            <input type="number" id="jVelPerc" value="20" min="1" max="100" step="1" />
          </div>
          <div class="param-field">
            <label>加速百分比(%)</label>
            <input type="number" id="jAccPerc" value="10" min="1" max="100" step="1" />
          </div>
          <div class="param-field">
            <label>减速百分比(%)</label>
            <input type="number" id="jDecPerc" value="10" min="1" max="100" step="1" />
          </div>
          <div class="param-field">
            <label>加加速百分比(%)</label>
            <input type="number" id="jJerkPerc" value="10" min="1" max="100" step="1" />
          </div>
        </div>

        <div class="action-group">
          <button class="btn-primary action-main" id="btnMoveJ" onclick="execMoveJoint()">执行关节插补 (MoveJ)</button>
          <div class="action-sub-row">
            <button onclick="previewFK()">正解预览 → 填入笛卡尔框</button>
            <button onclick="execMoveLineFromJoints()">按此关节目标做直线插补</button>
          </div>
        </div>
      </div>

      <!-- 面板 2：目标笛卡尔位姿输入 -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">目标笛卡尔位姿控制 <span class="unit-tag">m / ° (ZYX欧拉角)</span></div>
        </div>

        <div class="toolbar">
          <button class="btn-sm" onclick="fillCartFromCurrent()">填入当前笛卡尔位姿</button>
        </div>

        <div class="step-bar">
          <span>位置步长:</span>
          <button class="step-chip" onclick="setPosStep(0.005, this)">5mm</button>
          <button class="step-chip active" onclick="setPosStep(0.01, this)">10mm</button>
          <button class="step-chip" onclick="setPosStep(0.05, this)">50mm</button>
          <span style="margin-left:6px;">姿态:</span>
          <button class="step-chip" onclick="setRotStep(1, this)">1°</button>
          <button class="step-chip active" onclick="setRotStep(5, this)">5°</button>
        </div>

        <div class="input-rows" id="targetCartRows"></div>

        <div class="params-box">
          <div class="param-field">
            <label>直线最大速度</label>
            <input type="number" id="lMaxVel" value="50" min="1" max="3000" step="5" />
          </div>
          <div class="param-field">
            <label>直线最大加速</label>
            <input type="number" id="lMaxAcc" value="450" min="1" max="5000" step="10" />
          </div>
          <div class="param-field">
            <label>直线最大减速</label>
            <input type="number" id="lMaxDec" value="450" min="1" max="5000" step="10" />
          </div>
          <div class="param-field">
            <label>最大加加速度</label>
            <input type="number" id="lMaxJerk" value="100" min="1" max="10000" step="10" />
          </div>
        </div>

        <div class="action-group">
          <button class="btn-emerald action-main" id="btnMoveL" onclick="execMoveLine()">执行直线插补 (MoveL)</button>
          <div class="action-sub-row">
            <button onclick="previewIK()">逆解预览 → 填入关节框</button>
            <button onclick="execMoveJointFromCart()">按此笛卡尔位姿做关节插补</button>
          </div>
        </div>
      </div>
    </div>
  </div>

  <!-- 底部操作日志 -->
  <div class="card log-card">
    <div class="card-header">
      <div class="card-title" style="font-size:14px;">运行与操作日志</div>
      <button class="btn-sm" onclick="document.getElementById('logBox').innerHTML=''">清空日志</button>
    </div>
    <div class="log-box" id="logBox"></div>
  </div>
)WEBUI2"
R"WEBUI3(
<script>
const CART_META = [
  { key: 'x',  label: 'X 位置',  sub: 'm',  stepType: 'pos', dec: 6 },
  { key: 'y',  label: 'Y 位置',  sub: 'm',  stepType: 'pos', dec: 6 },
  { key: 'z',  label: 'Z 位置',  sub: 'm',  stepType: 'pos', dec: 6 },
  { key: 'rz', label: 'Rz (Yaw)',   sub: '° 绕Z', stepType: 'rot', dec: 4 },
  { key: 'ry', label: 'Ry (Pitch)', sub: '° 绕Y', stepType: 'rot', dec: 4 },
  { key: 'rx', label: 'Rx (Roll)',  sub: '° 绕X', stepType: 'rot', dec: 4 }
];

let liveState = null;
let initializedInputs = false;
let jointStep = 5.0;
let posStep = 0.01;
let rotStep = 5.0;

function addLog(msg, level = '') {
  const box = document.getElementById('logBox');
  const now = new Date().toLocaleTimeString('zh-CN', { hour12: false });
  const div = document.createElement('div');
  div.className = 'log-line ' + level;
  div.textContent = `[${now}] ${msg}`;
  box.appendChild(div);
  box.scrollTop = box.scrollHeight;
}

function initDOM() {
  // 当前关节读数卡片
  const cjGrid = document.getElementById('curJointsGrid');
  let cjHtml = '';
  for (let i = 1; i <= 6; i++) {
    cjHtml += `
      <div class="readout-item">
        <div class="readout-label"><span>关节 J${i}</span><span>deg</span></div>
        <div class="readout-val" id="cur_j${i}">--</div>
        <div class="readout-sub" id="cur_inc${i}">Inc: --</div>
      </div>`;
  }
  cjGrid.innerHTML = cjHtml;

  // 当前笛卡尔读数卡片
  const ccGrid = document.getElementById('curCartGrid');
  let ccHtml = '';
  for (const m of CART_META) {
    ccHtml += `
      <div class="readout-item">
        <div class="readout-label"><span>${m.label}</span><span>${m.sub}</span></div>
        <div class="readout-val" id="cur_${m.key}">--</div>
        <div class="readout-sub" id="cur_sub_${m.key}">--</div>
      </div>`;
  }
  ccGrid.innerHTML = ccHtml;

  // 从站条
  const sStrip = document.getElementById('slaveStrip');
  const sNames = ['0:MSC', '1:J1', '2:J2', '3:J3', '4:J4', '5:J5', '6:J6', '7:Grip'];
  sStrip.innerHTML = sNames.map((n, idx) => `<span class="slave-pill" id="sp_${idx}">${n}</span>`).join('');

  // 目标关节输入行
  const tjRows = document.getElementById('targetJointRows');
  let tjHtml = '';
  for (let i = 1; i <= 6; i++) {
    tjHtml += `
      <div class="input-row">
        <div class="axis-name">关节 J${i} <small>(°)</small></div>
        <button class="nudge-btn" onclick="nudgeJoint(${i}, -1)">-</button>
        <input type="number" id="in_j${i}" value="0" step="0.1" oninput="updateDeltas()" />
        <button class="nudge-btn" onclick="nudgeJoint(${i}, 1)">+</button>
        <div class="delta-tag" id="dj_${i}">Δ 0.00°</div>
      </div>`;
  }
  tjRows.innerHTML = tjHtml;

  // 目标笛卡尔输入行
  const tcRows = document.getElementById('targetCartRows');
  let tcHtml = '';
  for (const m of CART_META) {
    const st = m.stepType === 'pos' ? '0.001' : '0.1';
    tcHtml += `
      <div class="input-row">
        <div class="axis-name">${m.label}</div>
        <button class="nudge-btn" onclick="nudgeCart('${m.key}', '${m.stepType}', -1)">-</button>
        <input type="number" id="in_${m.key}" value="0" step="${st}" oninput="updateDeltas()" />
        <button class="nudge-btn" onclick="nudgeCart('${m.key}', '${m.stepType}', 1)">+</button>
        <div class="delta-tag" id="dc_${m.key}">Δ 0</div>
      </div>`;
  }
  tcRows.innerHTML = tcHtml;
}

function setJointStep(v, btn) {
  jointStep = v;
  btn.parentElement.querySelectorAll('.step-chip').forEach(el => el.classList.remove('active'));
  btn.classList.add('active');
}
function setPosStep(v, btn) {
  posStep = v;
  const chips = btn.parentElement.querySelectorAll('.step-chip');
  [chips[0], chips[1], chips[2]].forEach(el => el.classList.remove('active'));
  btn.classList.add('active');
}
function setRotStep(v, btn) {
  rotStep = v;
  const chips = btn.parentElement.querySelectorAll('.step-chip');
  [chips[3], chips[4]].forEach(el => el.classList.remove('active'));
  btn.classList.add('active');
}

function nudgeJoint(idx, dir) {
  const el = document.getElementById(`in_j${idx}`);
  const cur = parseFloat(el.value) || 0;
  el.value = (cur + dir * jointStep).toFixed(4);
  updateDeltas();
}

function nudgeCart(key, type, dir) {
  const el = document.getElementById(`in_${key}`);
  const cur = parseFloat(el.value) || 0;
  const step = type === 'pos' ? posStep : rotStep;
  const dec = type === 'pos' ? 6 : 4;
  el.value = (cur + dir * step).toFixed(dec);
  updateDeltas();
}

function updateDeltas() {
  if (!liveState) return;
  for (let i = 1; i <= 6; i++) {
    const target = parseFloat(document.getElementById(`in_j${i}`).value) || 0;
    const diff = target - liveState.joints[i - 1];
    const tag = document.getElementById(`dj_${i}`);
    tag.textContent = `Δ ${diff >= 0 ? '+' : ''}${diff.toFixed(2)}°`;
    tag.className = 'delta-tag' + (Math.abs(diff) > 0.05 ? ' changed' : '');
  }
  for (const m of CART_META) {
    const target = parseFloat(document.getElementById(`in_${m.key}`).value) || 0;
    const diff = target - liveState.cartesian[m.key];
    const tag = document.getElementById(`dc_${m.key}`);
    if (m.stepType === 'pos') {
      tag.textContent = `Δ ${diff >= 0 ? '+' : ''}${(diff * 1000).toFixed(1)}mm`;
      tag.className = 'delta-tag' + (Math.abs(diff) > 0.0005 ? ' changed' : '');
    } else {
      tag.textContent = `Δ ${diff >= 0 ? '+' : ''}${diff.toFixed(2)}°`;
      tag.className = 'delta-tag' + (Math.abs(diff) > 0.05 ? ' changed' : '');
    }
  }
}

function fillJointsFromCurrent() {
  if (!liveState) return;
  for (let i = 1; i <= 6; i++) {
    document.getElementById(`in_j${i}`).value = liveState.joints[i - 1].toFixed(4);
  }
  updateDeltas();
  addLog('已将当前实时关节角度填入目标关节框');
}

function fillCartFromCurrent() {
  if (!liveState) return;
  for (const m of CART_META) {
    document.getElementById(`in_${m.key}`).value = liveState.cartesian[m.key].toFixed(m.dec);
  }
  updateDeltas();
  addLog('已将当前实时笛卡尔位姿填入目标笛卡尔框');
}

function syncAllFromCurrent() {
  fillJointsFromCurrent();
  fillCartFromCurrent();
}

function fillJointPreset(arr, name) {
  for (let i = 1; i <= 6; i++) {
    document.getElementById(`in_j${i}`).value = arr[i - 1].toFixed(4);
  }
  updateDeltas();
  addLog(`已填入预设【${name}】关节角，点击“执行关节插补”即可运动`);
}

function readJointInputs() {
  const obj = {};
  for (let i = 1; i <= 6; i++) {
    const v = parseFloat(document.getElementById(`in_j${i}`).value);
    if (!Number.isFinite(v)) {
      addLog(`关节 J${i} 输入值无效`, 'err');
      return null;
    }
    obj[`j${i}`] = v;
  }
  obj.velPerc  = parseFloat(document.getElementById('jVelPerc').value)  || 20;
  obj.accPerc  = parseFloat(document.getElementById('jAccPerc').value)  || 10;
  obj.decPerc  = parseFloat(document.getElementById('jDecPerc').value)  || 10;
  obj.jerkPerc = parseFloat(document.getElementById('jJerkPerc').value) || 10;
  return obj;
}

function readCartInputs() {
  const obj = {};
  for (const m of CART_META) {
    const v = parseFloat(document.getElementById(`in_${m.key}`).value);
    if (!Number.isFinite(v)) {
      addLog(`笛卡尔 ${m.label} 输入值无效`, 'err');
      return null;
    }
    obj[m.key] = v;
  }
  obj.maxVel  = parseFloat(document.getElementById('lMaxVel').value)  || 50;
  obj.maxAcc  = parseFloat(document.getElementById('lMaxAcc').value)  || 450;
  obj.maxDec  = parseFloat(document.getElementById('lMaxDec').value)  || 450;
  obj.maxJerk = parseFloat(document.getElementById('lMaxJerk').value) || 100;
  obj.velPerc  = parseFloat(document.getElementById('jVelPerc').value)  || 20;
  obj.accPerc  = parseFloat(document.getElementById('jAccPerc').value)  || 10;
  obj.decPerc  = parseFloat(document.getElementById('jDecPerc').value)  || 10;
  obj.jerkPerc = parseFloat(document.getElementById('jJerkPerc').value) || 10;
  return obj;
}

async function apiPost(url, payload) {
  try {
    const res = await fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload || {})
    });
    return await res.json();
  } catch (e) {
    addLog(`请求失败 (${url}): ${e.message}`, 'err');
    return null;
  }
}

async function requestPowerOn() {
  const r = await apiPost('/api/power_on', {});
  if (r) addLog(r.msg, r.ok ? 'ok' : 'err');
}

async function stopMotion() {
  const r = await apiPost('/api/stop', {});
  if (r) addLog(r.msg, 'warn');
}

async function previewFK() {
  const p = readJointInputs();
  if (!p) return;
  const r = await apiPost('/api/fk', p);
  if (!r) return;
  if (!r.ok) { addLog(r.msg, 'err'); return; }
  for (const m of CART_META) {
    document.getElementById(`in_${m.key}`).value = r.cartesian[m.key].toFixed(m.dec);
  }
  updateDeltas();
  addLog(`正解预览成功 -> X=${r.cartesian.x.toFixed(4)}m, Y=${r.cartesian.y.toFixed(4)}m, Z=${r.cartesian.z.toFixed(4)}m`, 'ok');
}

async function previewIK() {
  const p = readCartInputs();
  if (!p) return;
  const r = await apiPost('/api/ik', p);
  if (!r) return;
  if (!r.ok) { addLog(r.msg, 'err'); return; }
  for (let i = 1; i <= 6; i++) {
    document.getElementById(`in_j${i}`).value = r.joints[i - 1].toFixed(4);
  }
  updateDeltas();
  addLog(`逆解预览成功 -> [${r.joints.map(v => v.toFixed(2) + '°').join(', ')}]`, 'ok');
}

async function execMoveJoint() {
  const p = readJointInputs();
  if (!p) return;
  const r = await apiPost('/api/move_joint', p);
  if (!r) return;
  addLog(r.msg + (r.points ? `（共 ${r.points} 点，预计 ${r.durationSec.toFixed(2)} 秒）` : ''), r.ok ? 'ok' : 'err');
}

async function execMoveLine() {
  const p = readCartInputs();
  if (!p) return;
  const r = await apiPost('/api/move_line', p);
  if (!r) return;
  addLog(r.msg + (r.points ? `（共 ${r.points} 点，预计 ${r.durationSec.toFixed(2)} 秒）` : ''), r.ok ? 'ok' : 'err');
}

async function execMoveJointFromCart() {
  const p = readCartInputs();
  if (!p) return;
  const r = await apiPost('/api/move_joint_cartesian', p);
  if (!r) return;
  if (r.ok && r.targetJoints) {
    for (let i = 1; i <= 6; i++) {
      document.getElementById(`in_j${i}`).value = r.targetJoints[i - 1].toFixed(4);
    }
    updateDeltas();
  }
  addLog(r.msg + (r.points ? `（共 ${r.points} 点，预计 ${r.durationSec.toFixed(2)} 秒）` : ''), r.ok ? 'ok' : 'err');
}

async function execMoveLineFromJoints() {
  const jp = readJointInputs();
  if (!jp) return;
  const fkRes = await apiPost('/api/fk', jp);
  if (!fkRes || !fkRes.ok) {
    if (fkRes) addLog(fkRes.msg, 'err');
    return;
  }
  for (const m of CART_META) {
    document.getElementById(`in_${m.key}`).value = fkRes.cartesian[m.key].toFixed(m.dec);
  }
  updateDeltas();
  await execMoveLine();
}

async function pollState() {
  try {
    const res = await fetch('/api/state', { cache: 'no-store' });
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const s = await res.json();
    liveState = s;

    document.getElementById('connDot').className = 'dot ok';
    document.getElementById('connText').textContent = '控制器在线';

    const opCount = s.slavesOp.reduce((a, b) => a + (b ? 1 : 0), 0);
    document.getElementById('ecDot').className = 'dot ' + (opCount === 8 ? 'ok' : 'warn');
    document.getElementById('ecText').textContent = `从站: ${opCount}/8 OP`;
    s.slavesOp.forEach((op, idx) => {
      const pill = document.getElementById(`sp_${idx}`);
      if (pill) pill.className = 'slave-pill' + (op ? ' op' : '');
    });

    const pwrDot = document.getElementById('pwrDot');
    const pwrText = document.getElementById('pwrText');
    const btnPwr = document.getElementById('btnPowerOn');
    if (s.powerStatus) {
      pwrDot.className = 'dot ok';
      pwrText.textContent = '伺服: 已使能';
      btnPwr.disabled = true;
    } else if (s.needPowerOn) {
      pwrDot.className = 'dot warn';
      pwrText.textContent = `伺服: 上使能中 (${s.powerStep}/5)`;
      btnPwr.disabled = true;
    } else {
      pwrDot.className = 'dot err';
      pwrText.textContent = '伺服: 未使能';
      btnPwr.disabled = false;
    }

    const motDot = document.getElementById('motDot');
    const motText = document.getElementById('motText');
    if (s.inMotion) {
      motDot.className = 'dot warn';
      motText.textContent = `运动中 (剩余 ${s.queuePoints} 点 | ${(s.queuePoints * 0.001).toFixed(2)}s)`;
    } else {
      motDot.className = 'dot ok';
      motText.textContent = '状态: 静止待命';
    }

    for (let i = 1; i <= 6; i++) {
      document.getElementById(`cur_j${i}`).textContent = s.joints[i - 1].toFixed(4) + '°';
      document.getElementById(`cur_inc${i}`).textContent = 'Inc: ' + s.inc[i - 1];
    }

    for (const m of CART_META) {
      const val = s.cartesian[m.key];
      if (m.stepType === 'pos') {
        document.getElementById(`cur_${m.key}`).textContent = val.toFixed(6) + ' m';
        document.getElementById(`cur_sub_${m.key}`).textContent = (val * 1000).toFixed(2) + ' mm';
      } else {
        document.getElementById(`cur_${m.key}`).textContent = val.toFixed(4) + '°';
        document.getElementById(`cur_sub_${m.key}`).textContent = (val * Math.PI / 180).toFixed(5) + ' rad';
      }
    }

    if (!initializedInputs) {
      initializedInputs = true;
      syncAllFromCurrent();
      addLog('已连接至机械臂控制器，并自动读取当前关节角与笛卡尔位姿作为初始目标值', 'ok');
    } else {
      updateDeltas();
    }
  } catch (e) {
    document.getElementById('connDot').className = 'dot err';
    document.getElementById('connText').textContent = '通信断开';
  }
}

initDOM();
pollState();
setInterval(pollState, 100);
</script>
)WEBUI3"
R"WEBUI4(
<script>
// ==================== 离线原生 WebGL URDF + STL 实时 3D 渲染引擎 ====================
(function() {
  // 控制器 MDH 关节正方向到 URDF 关节轴正方向的精确映射（Joint4, Joint5 在 URDF 中轴向相反）
  const URDF_JOINT_SIGN = {
    Joint1: 1, Joint2: 1, Joint3: 1, Joint4: -1, Joint5: -1, Joint6: 1
  };
  const LINK_COLORS = {
    base_link: [0.22, 0.26, 0.33],
    Link1:     [0.86, 0.89, 0.93],
    Link2:     [0.91, 0.93, 0.96],
    Link3:     [0.87, 0.90, 0.94],
    Link4:     [0.32, 0.38, 0.47],
    Link5:     [0.90, 0.92, 0.95],
    Link6:     [0.20, 0.24, 0.31]
  };
  // Link6 坐标系原点到法兰末端中心 TCP 的偏置 (0.1665 - 0.107 = 0.0595m)
  const LINK6_TO_TCP_Z = 0.0595;

  const viewerOpts = { ghost: true, trail: true, axes: true };
  let gl = null;
  let meshProg = null;
  let lineProg = null;
  let urdfModel = null; // { rootLink, links: {}, joints: [] }
  let gridBuffer = null, gridCount = 0;
  let dynamicLineBuf = null;

  // 平滑插值关节角（60FPS 渲染）
  let dispJointsDeg = [0, 0, 0, 0, 0, 0];
  let hasLiveJoints = false;
  const tcpTrail = []; // [[x,y,z], ...]
  const MAX_TRAIL = 800;

  // 球坐标相机（Z轴向上，单位：米）
  const cam = {
    target: [0.08, 0.08, 0.48],
    azimuth: 0.72,
    elevation: 0.36,
    distance: 1.72,
    dragging: false,
    button: 0,
    lastX: 0,
    lastY: 0
  };

  window.setCamPreset = function(mode) {
    if (mode === 'iso') {
      cam.target = [0.08, 0.08, 0.48];
      cam.azimuth = 0.72;
      cam.elevation = 0.36;
      cam.distance = 1.72;
    } else if (mode === 'drawing') {
      // 与图纸完全一致：从 -X 看向 +X，此时 +Y 水平向左，+Z 竖直向上
      cam.target = [0.0, 0.12, 0.56];
      cam.azimuth = Math.PI;
      cam.elevation = 0.0;
      cam.distance = 1.78;
    } else if (mode === 'side') {
      // 从 -Y 看向 +Y，+X 水平向右，+Z 竖直向上
      cam.target = [0.18, 0.08, 0.50];
      cam.azimuth = -Math.PI / 2;
      cam.elevation = 0.05;
      cam.distance = 1.75;
    } else if (mode === 'top') {
      cam.target = [0.12, 0.08, 0.40];
      cam.azimuth = 0.0;
      cam.elevation = 1.48;
      cam.distance = 1.85;
    }
  };

  window.toggleViewerOpt = function(key, btn) {
    viewerOpts[key] = !viewerOpts[key];
    if (viewerOpts[key]) btn.classList.add('active');
    else btn.classList.remove('active');
  };

  window.clearTcpTrail = function() {
    tcpTrail.length = 0;
  };

  // ---------- 列主序 4x4 矩阵工具 ----------
  function mat4Identity() {
    const m = new Float32Array(16);
    m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1;
    return m;
  }

  function mat4Mul(a, b) {
    const out = new Float32Array(16);
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
      out[c * 4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
      out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
      out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return out;
  }

  // URDF origin: xyz + rpy (roll 绕X, pitch 绕Y, yaw 绕Z, R = Rz(yaw)*Ry(pitch)*Rx(roll))
  function mat4FromOriginRPY(xyz, rpy) {
    const r = rpy[0], p = rpy[1], y = rpy[2];
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    const m = new Float32Array(16);
    m[0]  = cy * cp;
    m[1]  = sy * cp;
    m[2]  = -sp;
    m[3]  = 0;
    m[4]  = cy * sp * sr - sy * cr;
    m[5]  = sy * sp * sr + cy * cr;
    m[6]  = cp * sr;
    m[7]  = 0;
    m[8]  = cy * sp * cr + sy * sr;
    m[9]  = sy * sp * cr - cy * sr;
    m[10] = cp * cr;
    m[11] = 0;
    m[12] = xyz[0];
    m[13] = xyz[1];
    m[14] = xyz[2];
    m[15] = 1;
    return m;
  }

  function mat4FromAxisAngle(axis, rad) {
    let x = axis[0], y = axis[1], z = axis[2];
    const len = Math.hypot(x, y, z) || 1;
    x /= len; y /= len; z /= len;
    const c = Math.cos(rad), s = Math.sin(rad), t = 1 - c;
    const m = new Float32Array(16);
    m[0]  = t * x * x + c;     m[1]  = t * x * y + s * z; m[2]  = t * x * z - s * y; m[3]  = 0;
    m[4]  = t * x * y - s * z; m[5]  = t * y * y + c;     m[6]  = t * y * z + s * x; m[7]  = 0;
    m[8]  = t * x * z + s * y; m[9]  = t * y * z - s * x; m[10] = t * z * z + c;     m[11] = 0;
    m[12] = 0;                 m[13] = 0;                 m[14] = 0;                 m[15] = 1;
    return m;
  }

  function mat4Perspective(fovRad, aspect, near, far) {
    const f = 1.0 / Math.tan(fovRad / 2);
    const nf = 1.0 / (near - far);
    const m = new Float32Array(16);
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (far + near) * nf;
    m[11] = -1;
    m[14] = (2 * far * near) * nf;
    return m;
  }

  function mat4LookAt(eye, target, up) {
    let fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2];
    let fl = Math.hypot(fx, fy, fz) || 1;
    fx /= fl; fy /= fl; fz /= fl;

    let sx = fy * up[2] - fz * up[1];
    let sy = fz * up[0] - fx * up[2];
    let sz = fx * up[1] - fy * up[0];
    let sl = Math.hypot(sx, sy, sz) || 1;
    sx /= sl; sy /= sl; sz /= sl;

    const ux = sy * fz - sz * fy;
    const uy = sz * fx - sx * fz;
    const uz = sx * fy - sy * fx;

    const m = new Float32Array(16);
    m[0] = sx;  m[4] = sy;  m[8]  = sz;  m[12] = -(sx * eye[0] + sy * eye[1] + sz * eye[2]);
    m[1] = ux;  m[5] = uy;  m[9]  = uz;  m[13] = -(ux * eye[0] + uy * eye[1] + uz * eye[2]);
    m[2] = -fx; m[6] = -fy; m[10] = -fz; m[14] =  (fx * eye[0] + fy * eye[1] + fz * eye[2]);
    m[3] = 0;   m[7] = 0;   m[11] = 0;   m[15] = 1;
    return m;
  }

  function transformPoint(m, p) {
    return [
      m[0] * p[0] + m[4] * p[1] + m[8]  * p[2] + m[12],
      m[1] * p[0] + m[5] * p[1] + m[9]  * p[2] + m[13],
      m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]
    ];
  }

  // ---------- 着色器编译 ----------
  function compileShader(type, src) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
      console.error('Shader error:', gl.getShaderInfoLog(s));
      gl.deleteShader(s);
      return null;
    }
    return s;
  }

  function createProgram(vsSrc, fsSrc) {
    const vs = compileShader(gl.VERTEX_SHADER, vsSrc);
    const fs = compileShader(gl.FRAGMENT_SHADER, fsSrc);
    const p = gl.createProgram();
    gl.attachShader(p, vs);
    gl.attachShader(p, fs);
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
      console.error('Program link error:', gl.getProgramInfoLog(p));
      return null;
    }
    return p;
  }

  function initWebGL() {
    const canvas = document.getElementById('robotCanvas');
    gl = canvas.getContext('webgl', { antialias: true, alpha: false });
    if (!gl) {
      document.getElementById('viewerLoadingText').textContent = '当前浏览器不支持 WebGL 3D 加速';
      return false;
    }

    const meshVS = `
      attribute vec3 aPos;
      attribute vec3 aNormal;
      uniform mat4 uProjView;
      uniform mat4 uModel;
      varying vec3 vNormal;
      varying vec3 vWorldPos;
      void main() {
        vec4 wp = uModel * vec4(aPos, 1.0);
        vWorldPos = wp.xyz;
        vNormal = mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNormal;
        gl_Position = uProjView * wp;
      }
    `;
    const meshFS = `
      precision mediump float;
      varying vec3 vNormal;
      varying vec3 vWorldPos;
      uniform vec4 uColor;
      uniform vec3 uEye;
      void main() {
        vec3 N = normalize(vNormal);
        vec3 V = normalize(uEye - vWorldPos);
        // 双面法线支持，防止个别 STL 三角面绕序相反变黑
        if (dot(N, V) < 0.0) N = -N;
        vec3 L1 = normalize(vec3(0.55, -0.45, 0.75));
        vec3 L2 = normalize(vec3(-0.6, 0.5, 0.35));
        float diff1 = max(dot(N, L1), 0.0);
        float diff2 = max(dot(N, L2), 0.0) * 0.38;
        float hemi = 0.28 + 0.14 * (N.z * 0.5 + 0.5);
        vec3 H = normalize(L1 + V);
        float spec = pow(max(dot(N, H), 0.0), 28.0) * 0.28;
        vec3 col = uColor.rgb * (hemi + diff1 * 0.62 + diff2) + vec3(spec);
        gl_FragColor = vec4(col, uColor.a);
      }
    `;
    meshProg = createProgram(meshVS, meshFS);

    const lineVS = `
      attribute vec3 aPos;
      attribute vec3 aCol;
      uniform mat4 uProjView;
      varying vec3 vCol;
      void main() {
        vCol = aCol;
        gl_Position = uProjView * vec4(aPos, 1.0);
      }
    `;
    const lineFS = `
      precision mediump float;
      varying vec3 vCol;
      void main() {
        gl_FragColor = vec4(vCol, 1.0);
      }
    `;
    lineProg = createProgram(lineVS, lineFS);

    // 创建地面网格 (Z = 0 安装底面，1.6m x 1.6m，每格 0.1m)
    const gVerts = [];
    const half = 0.8, step = 0.1;
    for (let i = -8; i <= 8; i++) {
      const v = i * step;
      const c = (i === 0) ? [0.32, 0.42, 0.56] : [0.16, 0.22, 0.31];
      gVerts.push(-half, v, 0, c[0], c[1], c[2], half, v, 0, c[0], c[1], c[2]);
      gVerts.push(v, -half, 0, c[0], c[1], c[2], v, half, 0, c[0], c[1], c[2]);
    }
    gridCount = gVerts.length / 6;
    gridBuffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, gridBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(gVerts), gl.STATIC_DRAW);

    dynamicLineBuf = gl.createBuffer();

    setupMouseControls(canvas);
    return true;
  }

  function setupMouseControls(canvas) {
    canvas.addEventListener('contextmenu', e => e.preventDefault());
    canvas.addEventListener('mousedown', e => {
      cam.dragging = true;
      cam.button = e.button;
      cam.lastX = e.clientX;
      cam.lastY = e.clientY;
    });
    window.addEventListener('mouseup', () => { cam.dragging = false; });
    window.addEventListener('mousemove', e => {
      if (!cam.dragging) return;
      const dx = e.clientX - cam.lastX;
      const dy = e.clientY - cam.lastY;
      cam.lastX = e.clientX;
      cam.lastY = e.clientY;

      if (cam.button === 0 && !e.shiftKey) {
        cam.azimuth -= dx * 0.0075;
        cam.elevation = Math.max(-1.45, Math.min(1.48, cam.elevation + dy * 0.0075));
      } else {
        // 右键或 Shift+左键平移
        const panScale = cam.distance * 0.0014;
        const sinA = Math.sin(cam.azimuth), cosA = Math.cos(cam.azimuth);
        const rx = -sinA, ry = cosA;
        cam.target[0] -= rx * dx * panScale;
        cam.target[1] -= ry * dx * panScale;
        cam.target[2] += dy * panScale;
      }
    });
    canvas.addEventListener('wheel', e => {
      e.preventDefault();
      const factor = e.deltaY > 0 ? 1.09 : 0.92;
      cam.distance = Math.max(0.35, Math.min(4.2, cam.distance * factor));
    }, { passive: false });
  }

  // ---------- 解析二进制 / ASCII STL ----------
  function parseSTL(arrayBuffer) {
    const dv = new DataView(arrayBuffer);
    if (arrayBuffer.byteLength > 84) {
      const triCount = dv.getUint32(80, true);
      if (84 + triCount * 50 === arrayBuffer.byteLength) {
        // 标准二进制 STL：交错存储 [px, py, pz, nx, ny, nz] * 3 * triCount
        const interleaved = new Float32Array(triCount * 18);
        let offset = 84;
        let outIdx = 0;
        for (let i = 0; i < triCount; i++) {
          let nx = dv.getFloat32(offset, true);
          let ny = dv.getFloat32(offset + 4, true);
          let nz = dv.getFloat32(offset + 8, true);
          const v0x = dv.getFloat32(offset + 12, true), v0y = dv.getFloat32(offset + 16, true), v0z = dv.getFloat32(offset + 20, true);
          const v1x = dv.getFloat32(offset + 24, true), v1y = dv.getFloat32(offset + 28, true), v1z = dv.getFloat32(offset + 32, true);
          const v2x = dv.getFloat32(offset + 36, true), v2y = dv.getFloat32(offset + 40, true), v2z = dv.getFloat32(offset + 44, true);
          offset += 50;

          if (nx * nx + ny * ny + nz * nz < 1e-8) {
            const ux = v1x - v0x, uy = v1y - v0y, uz = v1z - v0z;
            const vx = v2x - v0x, vy = v2y - v0y, vz = v2z - v0z;
            nx = uy * vz - uz * vy;
            ny = uz * vx - ux * vz;
            nz = ux * vy - uy * vx;
            const nl = Math.hypot(nx, ny, nz) || 1;
            nx /= nl; ny /= nl; nz /= nl;
          }

          interleaved[outIdx++] = v0x; interleaved[outIdx++] = v0y; interleaved[outIdx++] = v0z;
          interleaved[outIdx++] = nx;  interleaved[outIdx++] = ny;  interleaved[outIdx++] = nz;
          interleaved[outIdx++] = v1x; interleaved[outIdx++] = v1y; interleaved[outIdx++] = v1z;
          interleaved[outIdx++] = nx;  interleaved[outIdx++] = ny;  interleaved[outIdx++] = nz;
          interleaved[outIdx++] = v2x; interleaved[outIdx++] = v2y; interleaved[outIdx++] = v2z;
          interleaved[outIdx++] = nx;  interleaved[outIdx++] = ny;  interleaved[outIdx++] = nz;
        }
        return { data: interleaved, vertexCount: triCount * 3 };
      }
    }
    // ASCII STL 兜底解析
    const text = new TextDecoder().decode(arrayBuffer);
    const verts = [];
    const facetRe = /facet\s+normal\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)[\s\S]*?vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)[\s\S]*?vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)[\s\S]*?vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)/g;
    let m;
    while ((m = facetRe.exec(text)) !== null) {
      const nx = +m[1], ny = +m[2], nz = +m[3];
      verts.push(+m[4], +m[5], +m[6], nx, ny, nz, +m[7], +m[8], +m[9], nx, ny, nz, +m[10], +m[11], +m[12], nx, ny, nz);
    }
    return { data: new Float32Array(verts), vertexCount: verts.length / 6 };
  }

  function parseVec3(str, defVal) {
    if (!str) return defVal;
    const parts = str.trim().split(/\s+/).map(Number);
    return parts.length >= 3 ? [parts[0], parts[1], parts[2]] : defVal;
  }

  // ---------- 加载 URDF 与全部连杆 STL ----------
  async function loadRobotURDF() {
    const loadText = document.getElementById('viewerLoadingText');
    const progBar = document.getElementById('viewerProgressBar');
    const tagEl = document.getElementById('urdfModelTag');
    try {
      const res = await fetch('/api/urdf');
      if (!res.ok) throw new Error('URDF 文件加载失败 (HTTP ' + res.status + ')');
      const xmlText = await res.text();
      const doc = new DOMParser().parseFromString(xmlText, 'application/xml');
      const robotEl = doc.querySelector('robot');
      if (!robotEl) throw new Error('无效的 URDF XML');

      const robotName = robotEl.getAttribute('name') || 'Robot';
      const links = {};
      const childSet = new Set();

      robotEl.querySelectorAll('link').forEach(lEl => {
        const name = lEl.getAttribute('name');
        const visEl = lEl.querySelector('visual');
        let meshFile = null;
        let visOrigin = mat4Identity();
        if (visEl) {
          const origEl = visEl.querySelector('origin');
          if (origEl) {
            visOrigin = mat4FromOriginRPY(
              parseVec3(origEl.getAttribute('xyz'), [0, 0, 0]),
              parseVec3(origEl.getAttribute('rpy'), [0, 0, 0])
            );
          }
          const meshEl = visEl.querySelector('geometry > mesh');
          if (meshEl && meshEl.getAttribute('filename')) {
            const rawFn = meshEl.getAttribute('filename').replace(/\\/g, '/');
            meshFile = rawFn.split('/').pop();
          }
        }
        links[name] = { name, meshFile, visOrigin, vbo: null, vertexCount: 0, childJoints: [] };
      });

      const joints = [];
      robotEl.querySelectorAll('joint').forEach((jEl, idx) => {
        const name = jEl.getAttribute('name');
        const type = jEl.getAttribute('type') || 'fixed';
        const parent = jEl.querySelector('parent')?.getAttribute('link');
        const child = jEl.querySelector('child')?.getAttribute('link');
        const origEl = jEl.querySelector('origin');
        const axisEl = jEl.querySelector('axis');
        const xyz = parseVec3(origEl?.getAttribute('xyz'), [0, 0, 0]);
        const rpy = parseVec3(origEl?.getAttribute('rpy'), [0, 0, 0]);
        const axis = parseVec3(axisEl?.getAttribute('xyz'), [0, 0, 1]);
        const originMat = mat4FromOriginRPY(xyz, rpy);

        let jointIndex = -1;
        const m = name.match(/(\d+)/);
        if (m) jointIndex = parseInt(m[1], 10) - 1;
        else if (type !== 'fixed') jointIndex = idx;

        const sign = (URDF_JOINT_SIGN[name] !== undefined) ? URDF_JOINT_SIGN[name] : 1;
        const jObj = { name, type, parent, child, originMat, axis, jointIndex, sign };
        joints.push(jObj);
        childSet.add(child);
        if (links[parent]) links[parent].childJoints.push(jObj);
      });

      let rootLink = 'base_link';
      for (const ln of Object.keys(links)) {
        if (!childSet.has(ln)) { rootLink = ln; break; }
      }

      const meshLinks = Object.values(links).filter(l => l.meshFile);
      let loaded = 0;
      let totalTris = 0;
      progBar.style.width = '10%';

      await Promise.all(meshLinks.map(async (link) => {
        const mRes = await fetch('/meshes/' + encodeURIComponent(link.meshFile));
        if (!mRes.ok) throw new Error('网格加载失败: ' + link.meshFile);
        const buf = await mRes.arrayBuffer();
        const parsed = parseSTL(buf);
        const vbo = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
        gl.bufferData(gl.ARRAY_BUFFER, parsed.data, gl.STATIC_DRAW);
        link.vbo = vbo;
        link.vertexCount = parsed.vertexCount;
        totalTris += parsed.vertexCount / 3;
        loaded++;
        const pct = Math.round(10 + (loaded / meshLinks.length) * 90);
        progBar.style.width = pct + '%';
        loadText.textContent = `正在加载 STL 网格 (${loaded}/${meshLinks.length}): ${link.meshFile}`;
      }));

      urdfModel = { robotName, rootLink, links, joints };
      document.getElementById('viewerLoading').style.display = 'none';
      tagEl.textContent = `${robotName} · ${(totalTris / 1000).toFixed(0)}k 三角面`;
    } catch (err) {
      loadText.textContent = '3D 模型加载失败: ' + err.message;
      tagEl.textContent = '模型未就绪';
      console.error(err);
    }
  }

  // 计算给定控制器角度数组 (度) 下各连杆的世界变换矩阵
  function computeLinkTransforms(jointsDeg) {
    const out = {};
    if (!urdfModel) return out;
    function dfs(linkName, parentMat) {
      out[linkName] = parentMat;
      const link = urdfModel.links[linkName];
      if (!link) return;
      for (const j of link.childJoints) {
        let m = mat4Mul(parentMat, j.originMat);
        if (j.type === 'revolute' || j.type === 'continuous') {
          const qDeg = (j.jointIndex >= 0 && j.jointIndex < 6) ? jointsDeg[j.jointIndex] : 0;
          const qRad = (qDeg * Math.PI / 180.0) * j.sign;
          m = mat4Mul(m, mat4FromAxisAngle(j.axis, qRad));
        }
        dfs(j.child, m);
      }
    }
    dfs(urdfModel.rootLink, mat4Identity());
    return out;
  }

  function pushAxesLines(arr, frameMat, len) {
    const o = transformPoint(frameMat, [0, 0, 0]);
    const px = transformPoint(frameMat, [len, 0, 0]);
    const py = transformPoint(frameMat, [0, len, 0]);
    const pz = transformPoint(frameMat, [0, 0, len]);
    // X: 红, Y: 绿, Z: 蓝
    arr.push(o[0], o[1], o[2], 0.96, 0.28, 0.28, px[0], px[1], px[2], 0.96, 0.28, 0.28);
    arr.push(o[0], o[1], o[2], 0.20, 0.85, 0.45, py[0], py[1], py[2], 0.20, 0.85, 0.45);
    arr.push(o[0], o[1], o[2], 0.28, 0.62, 0.98, pz[0], pz[1], pz[2], 0.28, 0.62, 0.98);
  }

  function drawRobotMeshes(linkMats, projView, eye, overrideColor) {
    gl.useProgram(meshProg);
    const uPV = gl.getUniformLocation(meshProg, 'uProjView');
    const uMod = gl.getUniformLocation(meshProg, 'uModel');
    const uCol = gl.getUniformLocation(meshProg, 'uColor');
    const uEye = gl.getUniformLocation(meshProg, 'uEye');
    const aPos = gl.getAttribLocation(meshProg, 'aPos');
    const aNorm = gl.getAttribLocation(meshProg, 'aNormal');

    gl.uniformMatrix4fv(uPV, false, projView);
    gl.uniform3f(uEye, eye[0], eye[1], eye[2]);
    gl.enableVertexAttribArray(aPos);
    gl.enableVertexAttribArray(aNorm);

    for (const ln of Object.keys(urdfModel.links)) {
      const link = urdfModel.links[ln];
      if (!link.vbo || !linkMats[ln]) continue;
      const modelMat = mat4Mul(linkMats[ln], link.visOrigin);
      gl.uniformMatrix4fv(uMod, false, modelMat);

      if (overrideColor) {
        gl.uniform4f(uCol, overrideColor[0], overrideColor[1], overrideColor[2], overrideColor[3]);
      } else {
        const c = LINK_COLORS[ln] || [0.85, 0.88, 0.92];
        gl.uniform4f(uCol, c[0], c[1], c[2], 1.0);
      }

      gl.bindBuffer(gl.ARRAY_BUFFER, link.vbo);
      gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 24, 0);
      gl.vertexAttribPointer(aNorm, 3, gl.FLOAT, false, 24, 12);
      gl.drawArrays(gl.TRIANGLES, 0, link.vertexCount);
    }
  }

  function readTargetJointsFromUI() {
    const arr = [];
    for (let i = 1; i <= 6; i++) {
      const el = document.getElementById('in_j' + i);
      const v = el ? parseFloat(el.value) : 0;
      arr.push(Number.isFinite(v) ? v : 0);
    }
    return arr;
  }

  function renderFrame() {
    requestAnimationFrame(renderFrame);
    if (!gl) return;

    const canvas = gl.canvas;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.floor(canvas.clientWidth * dpr));
    const h = Math.max(1, Math.floor(canvas.clientHeight * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }

    gl.viewport(0, 0, w, h);
    gl.clearColor(0.055, 0.082, 0.145, 1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LESS);
    gl.depthMask(true);

    // 平滑跟踪实时关节角
    if (liveState && Array.isArray(liveState.joints)) {
      if (!hasLiveJoints) {
        for (let i = 0; i < 6; i++) dispJointsDeg[i] = liveState.joints[i];
        hasLiveJoints = true;
      } else {
        for (let i = 0; i < 6; i++) {
          dispJointsDeg[i] += (liveState.joints[i] - dispJointsDeg[i]) * 0.35;
        }
      }
    }

    const eye = [
      cam.target[0] + cam.distance * Math.cos(cam.elevation) * Math.cos(cam.azimuth),
      cam.target[1] + cam.distance * Math.cos(cam.elevation) * Math.sin(cam.azimuth),
      cam.target[2] + cam.distance * Math.sin(cam.elevation)
    ];
    const proj = mat4Perspective(42 * Math.PI / 180, w / h, 0.03, 15.0);
    const view = mat4LookAt(eye, cam.target, [0, 0, 1]);
    const projView = mat4Mul(proj, view);

    // 1. 绘制地面网格
    gl.useProgram(lineProg);
    const uLinePV = gl.getUniformLocation(lineProg, 'uProjView');
    const aLPos = gl.getAttribLocation(lineProg, 'aPos');
    const aLCol = gl.getAttribLocation(lineProg, 'aCol');
    gl.uniformMatrix4fv(uLinePV, false, projView);
    gl.enableVertexAttribArray(aLPos);
    gl.enableVertexAttribArray(aLCol);
    gl.bindBuffer(gl.ARRAY_BUFFER, gridBuffer);
    gl.vertexAttribPointer(aLPos, 3, gl.FLOAT, false, 24, 0);
    gl.vertexAttribPointer(aLCol, 3, gl.FLOAT, false, 24, 12);
    gl.drawArrays(gl.LINES, 0, gridCount);

    if (!urdfModel) return;

    // 2. 绘制实时机械臂实体
    const liveMats = computeLinkTransforms(dispJointsDeg);
    drawRobotMeshes(liveMats, projView, eye, null);

    // 计算当前末端 TCP 世界坐标与姿态 (Link6 沿 +Z 偏移 0.0595m 即法兰端面中心)
    let tcpMat = null;
    if (liveMats.Link6) {
      tcpMat = mat4Mul(liveMats.Link6, mat4FromOriginRPY([0, 0, LINK6_TO_TCP_Z], [0, 0, 0]));
      if (hasLiveJoints) {
        const tp = [tcpMat[12], tcpMat[13], tcpMat[14]];
        const last = tcpTrail.length > 0 ? tcpTrail[tcpTrail.length - 1] : null;
        if (!last || Math.hypot(tp[0] - last[0], tp[1] - last[1], tp[2] - last[2]) > 0.0015) {
          tcpTrail.push(tp);
          if (tcpTrail.length > MAX_TRAIL) tcpTrail.shift();
        }
      }
    }

    // 3. 绘制坐标轴（基坐标系 {0} 位于 z=0.18m + 末端法兰 TCP {6}）与 TCP 历史轨迹线
    const dynLines = [];
    if (viewerOpts.axes) {
      const base0Mat = mat4FromOriginRPY([0, 0, 0.18], [0, 0, 0]);
      pushAxesLines(dynLines, base0Mat, 0.16);
      if (tcpMat) {
        pushAxesLines(dynLines, tcpMat, 0.11);
      }
    }
    if (viewerOpts.trail && tcpTrail.length >= 2) {
      for (let i = 1; i < tcpTrail.length; i++) {
        const p0 = tcpTrail[i - 1], p1 = tcpTrail[i];
        dynLines.push(p0[0], p0[1], p0[2], 0.06, 0.82, 0.55, p1[0], p1[1], p1[2], 0.15, 0.95, 0.65);
      }
    }
    if (dynLines.length > 0) {
      gl.useProgram(lineProg);
      gl.uniformMatrix4fv(uLinePV, false, projView);
      gl.bindBuffer(gl.ARRAY_BUFFER, dynamicLineBuf);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLines), gl.DYNAMIC_DRAW);
      gl.enableVertexAttribArray(aLPos);
      gl.enableVertexAttribArray(aLCol);
      gl.vertexAttribPointer(aLPos, 3, gl.FLOAT, false, 24, 0);
      gl.vertexAttribPointer(aLCol, 3, gl.FLOAT, false, 24, 12);
      gl.drawArrays(gl.LINES, 0, dynLines.length / 6);
    }

    // 4. 绘制目标关节虚影（双通道深度预填充，消除多层半透明自重叠杂色）
    if (viewerOpts.ghost) {
      const targetJoints = readTargetJointsFromUI();
      let maxDiff = 0;
      for (let i = 0; i < 6; i++) {
        maxDiff = Math.max(maxDiff, Math.abs(targetJoints[i] - dispJointsDeg[i]));
      }
      if (maxDiff > 0.25) {
        const ghostMats = computeLinkTransforms(targetJoints);
        // Pass 1: 仅写深度缓冲，提取虚影最外层表面
        gl.colorMask(false, false, false, false);
        gl.depthMask(true);
        gl.depthFunc(gl.LESS);
        drawRobotMeshes(ghostMats, projView, eye, [0.22, 0.68, 0.98, 0.34]);

        // Pass 2: 在最外层深度表面上进行单次半透明混合
        gl.colorMask(true, true, true, true);
        gl.depthMask(false);
        gl.depthFunc(gl.EQUAL);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        drawRobotMeshes(ghostMats, projView, eye, [0.22, 0.68, 0.98, 0.34]);

        gl.disable(gl.BLEND);
        gl.depthMask(true);
        gl.depthFunc(gl.LESS);
      }
    }
  }

  if (initWebGL()) {
    loadRobotURDF();
    requestAnimationFrame(renderFrame);
  }
})();
</script>
</body>
</html>
)WEBUI4";
    return kHtml;
}

// 处理各 API 路由并返回 JSON 字符串
string handle_api_request(const string& method, const string& path, const string& body, int& status_code)
{
    std::lock_guard<std::mutex> lock(g_api_mtx);
    status_code = 200;

    if (g_general_6s == nullptr) {
        status_code = 503;
        return "{\"ok\":false,\"msg\":\"控制器尚未完成初始化\"}";
    }

    // 1. 查询当前状态：当前关节角度 + 当前笛卡尔位姿 + 使能/队列状态
    if (method == "GET" && path == "/api/state") {
        double cur_joints[6] = {0};
        int cur_inc[6] = {0};
        g_general_6s->getAllActPositionAngles(cur_joints, cur_inc);

        VectorXd q_vec(6);
        for (int i = 0; i < 6; ++i) {
            q_vec[i] = cur_joints[i];
        }
        MatrixXd T_cur;
        g_general_6s->calc_forward_kin(q_vec, T_cur);
        VectorXd mcs = g_general_6s->tr_2_MCS(T_cur);

        size_t q_elems = g_general_6s->get_angle_deque_size();
        size_t q_points = q_elems / 6;
        bool all_op = true;
        for (int i = 0; i < 8; ++i) {
            if (flag[i] != 1) {
                all_op = false;
            }
        }

        std::ostringstream oss;
        oss << "{"
            << "\"ok\":true,"
            << "\"powerStatus\":" << (PowerStatus ? "true" : "false") << ","
            << "\"needPowerOn\":" << (NeedPowerOn ? "true" : "false") << ","
            << "\"powerStep\":" << flag2 << ","
            << "\"allSlavesOp\":" << (all_op ? "true" : "false") << ","
            << "\"slavesOp\":[" << flag[0] << "," << flag[1] << "," << flag[2] << "," << flag[3]
            << "," << flag[4] << "," << flag[5] << "," << flag[6] << "," << flag[7] << "],"
            << "\"inMotion\":" << (q_points > 0 ? "true" : "false") << ","
            << "\"queuePoints\":" << q_points << ","
            << "\"inc\":[" << cur_inc[0] << "," << cur_inc[1] << "," << cur_inc[2] << ","
            << cur_inc[3] << "," << cur_inc[4] << "," << cur_inc[5] << "],"
            << "\"joints\":["
            << fmt_num(cur_joints[0], 6) << "," << fmt_num(cur_joints[1], 6) << ","
            << fmt_num(cur_joints[2], 6) << "," << fmt_num(cur_joints[3], 6) << ","
            << fmt_num(cur_joints[4], 6) << "," << fmt_num(cur_joints[5], 6) << "],"
            << "\"cartesian\":{"
            << "\"x\":" << fmt_num(mcs[0], 6) << ","
            << "\"y\":" << fmt_num(mcs[1], 6) << ","
            << "\"z\":" << fmt_num(mcs[2], 6) << ","
            << "\"rz\":" << fmt_num(rad2deg(mcs[3]), 6) << ","
            << "\"ry\":" << fmt_num(rad2deg(mcs[4]), 6) << ","
            << "\"rx\":" << fmt_num(rad2deg(mcs[5]), 6)
            << "}"
            << "}";
        return oss.str();
    }

    // 2. 请求伺服上使能
    if (method == "POST" && path == "/api/power_on") {
        if (PowerStatus) {
            return "{\"ok\":true,\"msg\":\"伺服已处于上使能状态\"}";
        }
        if (!NeedPowerOn) {
            flag2 = 0;
            NeedPowerOn = true;
        }
        bool all_op = true;
        for (int i = 0; i < 8; ++i) {
            if (flag[i] != 1) all_op = false;
        }
        if (!all_op) {
            return "{\"ok\":true,\"msg\":\"已发送上使能请求，等待全部 8 个 EtherCAT 从站进入 OP 状态后自动上电\"}";
        }
        return "{\"ok\":true,\"msg\":\"已触发伺服 CiA402 上使能序列，预计约 6~8 秒完成\"}";
    }

    // 3. 立即停止运动（清空插补轨迹队列）
    if (method == "POST" && path == "/api/stop") {
        g_general_6s->clear_angle_deque();
        return "{\"ok\":true,\"msg\":\"已立即停止运动并清空剩余插补轨迹队列\"}";
    }

    // 4. 正解预览：输入关节角(°)，返回笛卡尔位姿(m, °)
    if (method == "POST" && path == "/api/fk") {
        VectorXd q_vec(6);
        const char* keys[6] = {"j1", "j2", "j3", "j4", "j5", "j6"};
        for (int i = 0; i < 6; ++i) {
            if (!json_get_double(body, keys[i], q_vec[i])) {
                return "{\"ok\":false,\"msg\":\"缺少关节角参数\"}";
            }
        }
        MatrixXd T;
        g_general_6s->calc_forward_kin(q_vec, T);
        VectorXd mcs = g_general_6s->tr_2_MCS(T);
        std::ostringstream oss;
        oss << "{\"ok\":true,\"cartesian\":{"
            << "\"x\":" << fmt_num(mcs[0], 6) << ","
            << "\"y\":" << fmt_num(mcs[1], 6) << ","
            << "\"z\":" << fmt_num(mcs[2], 6) << ","
            << "\"rz\":" << fmt_num(rad2deg(mcs[3]), 6) << ","
            << "\"ry\":" << fmt_num(rad2deg(mcs[4]), 6) << ","
            << "\"rx\":" << fmt_num(rad2deg(mcs[5]), 6)
            << "}}";
        return oss.str();
    }

    // 5. 逆解预览：输入笛卡尔位姿(m, °)，以当前实时关节角为参考求解关节角(°)
    if (method == "POST" && path == "/api/ik") {
        double x, y, z, rz_deg, ry_deg, rx_deg;
        if (!json_get_double(body, "x", x) || !json_get_double(body, "y", y) ||
            !json_get_double(body, "z", z) || !json_get_double(body, "rz", rz_deg) ||
            !json_get_double(body, "ry", ry_deg) || !json_get_double(body, "rx", rx_deg)) {
            return "{\"ok\":false,\"msg\":\"缺少笛卡尔位姿参数 (x, y, z, rz, ry, rx)\"}";
        }

        double cur_joints[6] = {0};
        g_general_6s->getAllActPositionAngles(cur_joints, nullptr);
        VectorXd origin_acs(6);
        for (int i = 0; i < 6; ++i) origin_acs[i] = cur_joints[i];

        VectorXd target_mcs(6);
        target_mcs << x, y, z, deg2rad(rz_deg), deg2rad(ry_deg), deg2rad(rx_deg);
        MatrixXd T_goal = g_general_6s->rpy_2_tr(target_mcs);

        VectorXd sol_acs(6);
        g_general_6s->calc_inverse_kin(T_goal, origin_acs, sol_acs);

        double pos_err = 0.0;
        if (!verify_ik_solution(sol_acs, T_goal, 1e-3, 2e-2, pos_err)) {
            return "{\"ok\":false,\"msg\":\"目标笛卡尔位姿超出机械臂工作空间或处于奇异点，逆解无有效解\"}";
        }

        std::ostringstream oss;
        oss << "{\"ok\":true,\"joints\":["
            << fmt_num(sol_acs[0], 6) << "," << fmt_num(sol_acs[1], 6) << ","
            << fmt_num(sol_acs[2], 6) << "," << fmt_num(sol_acs[3], 6) << ","
            << fmt_num(sol_acs[4], 6) << "," << fmt_num(sol_acs[5], 6) << "]}";
        return oss.str();
    }

    // 6. 执行关节插补 (MoveJ)：基于目标关节角(°)
    if (method == "POST" && path == "/api/move_joint") {
        if (!PowerStatus) {
            return "{\"ok\":false,\"msg\":\"伺服未上使能，请等待使能完成或点击【伺服上使能】\"}";
        }
        if (g_general_6s->get_angle_deque_size() >= 6) {
            return "{\"ok\":false,\"msg\":\"机械臂当前正在执行轨迹，请等待运动完成或先点击【立即停止】\"}";
        }

        VectorXd target_acs(6);
        const char* keys[6] = {"j1", "j2", "j3", "j4", "j5", "j6"};
        for (int i = 0; i < 6; ++i) {
            if (!json_get_double(body, keys[i], target_acs[i])) {
                return "{\"ok\":false,\"msg\":\"缺少目标关节角度参数\"}";
            }
            if (std::fabs(target_acs[i]) > 360.0) {
                return "{\"ok\":false,\"msg\":\"目标关节角度超出 [-360°, 360°] 安全范围\"}";
            }
        }

        double vel_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "velPerc", 20.0)));
        double acc_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "accPerc", 10.0)));
        double dec_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "decPerc", 10.0)));
        double jerk_perc = std::max(1.0, std::min(100.0, json_get_double_or(body, "jerkPerc", 10.0)));

        double cur_joints[6] = {0};
        g_general_6s->getAllActPositionAngles(cur_joints, nullptr);
        VectorXd origin_acs(6);
        double max_diff = 0.0;
        for (int i = 0; i < 6; ++i) {
            origin_acs[i] = cur_joints[i];
            max_diff = std::max(max_diff, std::fabs(target_acs[i] - origin_acs[i]));
        }
        if (max_diff < 1e-3) {
            return "{\"ok\":true,\"points\":0,\"durationSec\":0,\"msg\":\"目标关节角与当前实际位置一致（偏差 < 0.001°），无需运动\"}";
        }

        std::deque<double> traj;
        VectorXd zero_vec = VectorXd::Zero(6);
        g_general_6s->move_joint_interp(
            target_acs, origin_acs, zero_vec, zero_vec,
            0.001, vel_perc, acc_perc, dec_perc, jerk_perc, traj);

        string err_msg;
        if (!validate_trajectory(traj, origin_acs, 2.5, err_msg)) {
            return "{\"ok\":false,\"msg\":\"" + json_escape(err_msg) + "\"}";
        }

        size_t pts = traj.size() / 6;
        g_general_6s->set_angle_deque(traj);

        std::ostringstream oss;
        oss << "{\"ok\":true,\"points\":" << pts
            << ",\"durationSec\":" << fmt_num(pts * 0.001, 3)
            << ",\"msg\":\"关节插补 (MoveJ) 轨迹已下发\"}";
        return oss.str();
    }

    // 7. 执行直线插补 (MoveL)：基于目标笛卡尔位姿(m, °)
    if (method == "POST" && path == "/api/move_line") {
        if (!PowerStatus) {
            return "{\"ok\":false,\"msg\":\"伺服未上使能，请等待使能完成或点击【伺服上使能】\"}";
        }
        if (g_general_6s->get_angle_deque_size() >= 6) {
            return "{\"ok\":false,\"msg\":\"机械臂当前正在执行轨迹，请等待运动完成或先点击【立即停止】\"}";
        }

        double x, y, z, rz_deg, ry_deg, rx_deg;
        if (!json_get_double(body, "x", x) || !json_get_double(body, "y", y) ||
            !json_get_double(body, "z", z) || !json_get_double(body, "rz", rz_deg) ||
            !json_get_double(body, "ry", ry_deg) || !json_get_double(body, "rx", rx_deg)) {
            return "{\"ok\":false,\"msg\":\"缺少目标笛卡尔位姿参数 (x, y, z, rz, ry, rx)\"}";
        }

        double max_vel  = std::max(0.1, json_get_double_or(body, "maxVel", 50.0));
        double max_acc  = std::max(0.1, json_get_double_or(body, "maxAcc", 450.0));
        double max_dec  = std::max(0.1, json_get_double_or(body, "maxDec", 450.0));
        double max_jerk = std::max(0.1, json_get_double_or(body, "maxJerk", 100.0));

        double cur_joints[6] = {0};
        g_general_6s->getAllActPositionAngles(cur_joints, nullptr);
        VectorXd origin_acs(6);
        for (int i = 0; i < 6; ++i) origin_acs[i] = cur_joints[i];

        MatrixXd T_orig;
        g_general_6s->calc_forward_kin(origin_acs, T_orig);
        VectorXd origin_mcs = g_general_6s->tr_2_MCS(T_orig);

        VectorXd target_mcs(6);
        target_mcs << x, y, z, deg2rad(rz_deg), deg2rad(ry_deg), deg2rad(rx_deg);
        MatrixXd T_goal = g_general_6s->rpy_2_tr(target_mcs);

        double pos_delta = (T_goal.block<3, 1>(0, 3) - T_orig.block<3, 1>(0, 3)).norm();
        double rot_delta = (T_goal.block<3, 3>(0, 0) - T_orig.block<3, 3>(0, 0)).norm();
        if (pos_delta < 1e-4 && rot_delta < 1e-3) {
            return "{\"ok\":true,\"points\":0,\"durationSec\":0,\"msg\":\"目标笛卡尔位姿与当前实际位姿一致，无需运动\"}";
        }

        // 先验证终点逆解可达性
        VectorXd target_acs_check(6);
        g_general_6s->calc_inverse_kin(T_goal, origin_acs, target_acs_check);
        double ik_pos_err = 0.0;
        if (!verify_ik_solution(target_acs_check, T_goal, 1e-3, 2e-2, ik_pos_err)) {
            return "{\"ok\":false,\"msg\":\"目标笛卡尔位姿不可达或处于奇异点，逆解校验未通过，已取消直线插补\"}";
        }

        std::deque<double> traj;
        g_general_6s->move_line_interp(
            target_mcs, origin_mcs, origin_acs,
            0.0, 0.0, 0.001,
            max_vel, max_acc, max_dec, max_jerk, traj);

        string err_msg;
        if (!validate_trajectory(traj, origin_acs, 2.5, err_msg)) {
            return "{\"ok\":false,\"msg\":\"" + json_escape(err_msg) + "\"}";
        }

        // 校验插补轨迹终点是否准确抵达目标笛卡尔位姿
        size_t pts = traj.size() / 6;
        VectorXd end_acs(6);
        for (int i = 0; i < 6; ++i) {
            end_acs[i] = traj[(pts - 1) * 6 + i];
        }
        double end_pos_err = 0.0;
        if (!verify_ik_solution(end_acs, T_goal, 2e-3, 3e-2, end_pos_err)) {
            return "{\"ok\":false,\"msg\":\"直线插补终点位姿误差超限（路径途中可能受奇异点影响），已拦截下发\"}";
        }

        g_general_6s->set_angle_deque(traj);

        std::ostringstream oss;
        oss << "{\"ok\":true,\"points\":" << pts
            << ",\"durationSec\":" << fmt_num(pts * 0.001, 3)
            << ",\"msg\":\"直线插补 (MoveL) 轨迹已下发\"}";
        return oss.str();
    }

    // 8. 基于目标笛卡尔位姿(m, °)求逆解后执行关节插补 (MoveJ)
    if (method == "POST" && path == "/api/move_joint_cartesian") {
        if (!PowerStatus) {
            return "{\"ok\":false,\"msg\":\"伺服未上使能，请等待使能完成或点击【伺服上使能】\"}";
        }
        if (g_general_6s->get_angle_deque_size() >= 6) {
            return "{\"ok\":false,\"msg\":\"机械臂当前正在执行轨迹，请等待运动完成或先点击【立即停止】\"}";
        }

        double x, y, z, rz_deg, ry_deg, rx_deg;
        if (!json_get_double(body, "x", x) || !json_get_double(body, "y", y) ||
            !json_get_double(body, "z", z) || !json_get_double(body, "rz", rz_deg) ||
            !json_get_double(body, "ry", ry_deg) || !json_get_double(body, "rx", rx_deg)) {
            return "{\"ok\":false,\"msg\":\"缺少目标笛卡尔位姿参数\"}";
        }

        double vel_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "velPerc", 20.0)));
        double acc_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "accPerc", 10.0)));
        double dec_perc  = std::max(1.0, std::min(100.0, json_get_double_or(body, "decPerc", 10.0)));
        double jerk_perc = std::max(1.0, std::min(100.0, json_get_double_or(body, "jerkPerc", 10.0)));

        double cur_joints[6] = {0};
        g_general_6s->getAllActPositionAngles(cur_joints, nullptr);
        VectorXd origin_acs(6);
        for (int i = 0; i < 6; ++i) origin_acs[i] = cur_joints[i];

        VectorXd target_mcs(6);
        target_mcs << x, y, z, deg2rad(rz_deg), deg2rad(ry_deg), deg2rad(rx_deg);
        MatrixXd T_goal = g_general_6s->rpy_2_tr(target_mcs);

        VectorXd target_acs(6);
        g_general_6s->calc_inverse_kin(T_goal, origin_acs, target_acs);
        double ik_pos_err = 0.0;
        if (!verify_ik_solution(target_acs, T_goal, 1e-3, 2e-2, ik_pos_err)) {
            return "{\"ok\":false,\"msg\":\"目标笛卡尔位姿不可达或处于奇异点，逆解无有效解\"}";
        }

        double max_diff = 0.0;
        for (int i = 0; i < 6; ++i) {
            max_diff = std::max(max_diff, std::fabs(target_acs[i] - origin_acs[i]));
        }
        if (max_diff < 1e-3) {
            return "{\"ok\":true,\"points\":0,\"durationSec\":0,\"msg\":\"目标位姿逆解关节角与当前位置一致，无需运动\"}";
        }

        std::deque<double> traj;
        VectorXd zero_vec = VectorXd::Zero(6);
        g_general_6s->move_joint_interp(
            target_acs, origin_acs, zero_vec, zero_vec,
            0.001, vel_perc, acc_perc, dec_perc, jerk_perc, traj);

        string err_msg;
        if (!validate_trajectory(traj, origin_acs, 2.5, err_msg)) {
            return "{\"ok\":false,\"msg\":\"" + json_escape(err_msg) + "\"}";
        }

        size_t pts = traj.size() / 6;
        g_general_6s->set_angle_deque(traj);

        std::ostringstream oss;
        oss << "{\"ok\":true,\"points\":" << pts
            << ",\"durationSec\":" << fmt_num(pts * 0.001, 3)
            << ",\"targetJoints\":["
            << fmt_num(target_acs[0], 6) << "," << fmt_num(target_acs[1], 6) << ","
            << fmt_num(target_acs[2], 6) << "," << fmt_num(target_acs[3], 6) << ","
            << fmt_num(target_acs[4], 6) << "," << fmt_num(target_acs[5], 6) << "]"
            << ",\"msg\":\"笛卡尔目标逆解完成，关节插补 (MoveJ) 轨迹已下发\"}";
        return oss.str();
    }

    status_code = 404;
    return "{\"ok\":false,\"msg\":\"未知 API 路径\"}";
}

bool send_all(int fd, const char* data, size_t len)
{
    size_t total = 0;
    while (total < len) {
        ssize_t n = send(fd, data + total, len - total, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        total += static_cast<size_t>(n);
    }
    return true;
}

string get_exe_dir()
{
    char buf[PATH_MAX] = {0};
    ssize_t len = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (len > 0) {
        buf[len] = '\0';
        string full(buf);
        size_t slash = full.find_last_of('/');
        if (slash != string::npos) {
            return full.substr(0, slash);
        }
    }
    return ".";
}

string url_decode(const string& src)
{
    string out;
    out.reserve(src.size());
    for (size_t i = 0; i < src.size(); ++i) {
        if (src[i] == '%' && i + 2 < src.size() &&
            std::isxdigit(static_cast<unsigned char>(src[i + 1])) &&
            std::isxdigit(static_cast<unsigned char>(src[i + 2]))) {
            char hex[3] = {src[i + 1], src[i + 2], '\0'};
            out.push_back(static_cast<char>(std::strtol(hex, nullptr, 16)));
            i += 2;
        } else if (src[i] == '+') {
            out.push_back(' ');
        } else {
            out.push_back(src[i]);
        }
    }
    return out;
}

bool read_file_bytes(const string& filepath, std::vector<char>& out)
{
    std::ifstream ifs(filepath.c_str(), std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        return false;
    }
    std::streamsize sz = ifs.tellg();
    if (sz <= 0 || sz > 64 * 1024 * 1024) {
        return false;
    }
    out.resize(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    return static_cast<bool>(ifs.read(out.data(), sz));
}

bool load_urdf_bytes(std::vector<char>& out)
{
    const string roots[2] = {"./S5-90 Eco", get_exe_dir() + "/S5-90 Eco"};
    for (int r = 0; r < 2; ++r) {
        if (read_file_bytes(roots[r] + "/S5-90 Eco 2024.10.11.urdf", out)) {
            return true;
        }
        DIR* dir = opendir(roots[r].c_str());
        if (dir != nullptr) {
            struct dirent* ent = nullptr;
            while ((ent = readdir(dir)) != nullptr) {
                string fn(ent->d_name);
                if (fn.size() > 5 && fn.substr(fn.size() - 5) == ".urdf") {
                    if (read_file_bytes(roots[r] + "/" + fn, out)) {
                        closedir(dir);
                        return true;
                    }
                }
            }
            closedir(dir);
        }
    }
    return false;
}

bool load_mesh_bytes(const string& filename, std::vector<char>& out)
{
    if (filename.empty() || filename == "." || filename == ".." ||
        filename.find('/') != string::npos || filename.find('\\') != string::npos ||
        filename.find("..") != string::npos) {
        return false;
    }
    const string mesh_dirs[2] = {"./S5-90 Eco/meshes", get_exe_dir() + "/S5-90 Eco/meshes"};
    for (int r = 0; r < 2; ++r) {
        if (read_file_bytes(mesh_dirs[r] + "/" + filename, out)) {
            return true;
        }
        // Linux 文件名大小写兼容兜底
        DIR* dir = opendir(mesh_dirs[r].c_str());
        if (dir != nullptr) {
            struct dirent* ent = nullptr;
            while ((ent = readdir(dir)) != nullptr) {
                if (strcasecmp(ent->d_name, filename.c_str()) == 0) {
                    if (read_file_bytes(mesh_dirs[r] + "/" + string(ent->d_name), out)) {
                        closedir(dir);
                        return true;
                    }
                }
            }
            closedir(dir);
        }
    }
    return false;
}

void send_http_response(int fd, int status_code, const string& content_type, const char* body, size_t body_len,
                        const string& cache_ctrl = "no-store, no-cache, must-revalidate")
{
    const char* reason = (status_code == 200) ? "OK"
                       : (status_code == 404) ? "Not Found"
                       : (status_code == 503) ? "Service Unavailable"
                       : "Bad Request";
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << status_code << " " << reason << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body_len << "\r\n"
        << "Cache-Control: " << cache_ctrl << "\r\n"
        << "Access-Control-Allow-Origin: *\r\n"
        << "Connection: close\r\n\r\n";
    string hdr_str = hdr.str();
    if (send_all(fd, hdr_str.c_str(), hdr_str.size())) {
        if (body_len > 0) {
            send_all(fd, body, body_len);
        }
    }
}

void handle_client(int fd)
{
    struct timeval rcv_tv, snd_tv;
    rcv_tv.tv_sec = 5;
    rcv_tv.tv_usec = 0;
    snd_tv.tv_sec = 15;
    snd_tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &snd_tv, sizeof(snd_tv));

    string raw;
    raw.reserve(2048);
    char buf[2048];
    size_t header_end = string::npos;

    while (raw.size() < 16384) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            close(fd);
            return;
        }
        raw.append(buf, static_cast<size_t>(n));
        header_end = raw.find("\r\n\r\n");
        if (header_end != string::npos) {
            break;
        }
    }

    if (header_end == string::npos) {
        close(fd);
        return;
    }

    // 解析首行 Method 与 Path
    size_t line_end = raw.find("\r\n");
    string req_line = raw.substr(0, line_end);
    std::istringstream iss(req_line);
    string method, path;
    iss >> method >> path;

    size_t q_pos = path.find('?');
    if (q_pos != string::npos) {
        path = path.substr(0, q_pos);
    }

    // 解析 Content-Length（大小写不敏感）
    size_t content_len = 0;
    string headers_lower = raw.substr(0, header_end);
    for (size_t i = 0; i < headers_lower.size(); ++i) {
        headers_lower[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(headers_lower[i])));
    }
    size_t cl_pos = headers_lower.find("content-length:");
    if (cl_pos != string::npos) {
        size_t val_start = cl_pos + std::strlen("content-length:");
        content_len = static_cast<size_t>(std::strtoul(headers_lower.c_str() + val_start, nullptr, 10));
        if (content_len > 65536) {
            close(fd);
            return;
        }
    }

    size_t body_start = header_end + 4;
    while (raw.size() - body_start < content_len) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            break;
        }
        raw.append(buf, static_cast<size_t>(n));
    }
    string body = raw.substr(body_start, content_len);

    if (method == "GET" && (path == "/" || path == "/index.html")) {
        const char* html = get_embedded_html();
        send_http_response(fd, 200, "text/html; charset=utf-8", html, std::strlen(html));
    } else if (method == "GET" && path == "/api/urdf") {
        std::vector<char> urdf_data;
        if (load_urdf_bytes(urdf_data)) {
            send_http_response(fd, 200, "application/xml; charset=utf-8", urdf_data.data(), urdf_data.size());
        } else {
            const char* err = "{\"ok\":false,\"msg\":\"未找到 S5-90 Eco 目录下的 URDF 文件\"}";
            send_http_response(fd, 404, "application/json; charset=utf-8", err, std::strlen(err));
        }
    } else if (method == "GET" && path.compare(0, 8, "/meshes/") == 0) {
        string mesh_name = url_decode(path.substr(8));
        std::vector<char> mesh_data;
        if (load_mesh_bytes(mesh_name, mesh_data)) {
            send_http_response(fd, 200, "application/octet-stream", mesh_data.data(), mesh_data.size(), "public, max-age=3600");
        } else {
            const char* err = "{\"ok\":false,\"msg\":\"未找到对应的 STL 模型文件\"}";
            send_http_response(fd, 404, "application/json; charset=utf-8", err, std::strlen(err));
        }
    } else if (path.compare(0, 5, "/api/") == 0) {
        int status_code = 200;
        string resp_json = handle_api_request(method, path, body, status_code);
        send_http_response(fd, status_code, "application/json; charset=utf-8", resp_json.c_str(), resp_json.size());
    } else {
        const char* not_found = "{\"ok\":false,\"msg\":\"Not Found\"}";
        send_http_response(fd, 404, "application/json; charset=utf-8", not_found, std::strlen(not_found));
    }

    close(fd);
}

void print_access_urls(int port)
{
    std::cout << "\n============================================================" << std::endl;
    std::cout << " ESTUN 6轴机械臂 Web 示教控制台已启动！" << std::endl;
    std::cout << " 工控机本机浏览器访问: http://127.0.0.1:" << port << std::endl;

    struct ifaddrs* ifaddr = nullptr;
    if (getifaddrs(&ifaddr) == 0 && ifaddr != nullptr) {
        for (struct ifaddrs* ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next) {
            if (ifa->ifa_addr == nullptr) continue;
            if (ifa->ifa_addr->sa_family == AF_INET) {
                char ip[INET_ADDRSTRLEN] = {0};
                struct sockaddr_in* sa = reinterpret_cast<struct sockaddr_in*>(ifa->ifa_addr);
                inet_ntop(AF_INET, &(sa->sin_addr), ip, INET_ADDRSTRLEN);
                if (std::strcmp(ip, "127.0.0.1") != 0) {
                    std::cout << " 局域网电脑浏览器访问: http://" << ip << ":" << port
                              << "  (网卡 " << ifa->ifa_name << ")" << std::endl;
                }
            }
        }
        freeifaddrs(ifaddr);
    }
    std::cout << "============================================================\n" << std::endl;
}

} // namespace

int start_webui(int port)
{
    signal(SIGPIPE, SIG_IGN);

    int server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) {
        perror("webui socket failed");
        return -1;
    }

    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(port));

    if (bind(server_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "[WebUI] 端口 " << port << " 绑定失败，请检查端口是否被占用（可传参更换端口，如 sudo ./test.out 8090）" << std::endl;
        close(server_fd);
        return -1;
    }

    if (listen(server_fd, 32) < 0) {
        perror("webui listen failed");
        close(server_fd);
        return -1;
    }

    print_access_urls(port);

    while (true) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        int client_fd = accept(server_fd, reinterpret_cast<struct sockaddr*>(&client_addr), &client_len);
        if (client_fd < 0) {
            continue;
        }
        std::thread t(handle_client, client_fd);
        t.detach();
    }

    close(server_fd);
    return 0;
}
