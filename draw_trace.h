#pragma once
// 笔内快照的存储与导出。此文件不读控制器、不生成轨迹、不发送指令。
#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#ifdef _WIN32
#include <direct.h>
#include <windows.h>
#else
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>
#endif

struct DrawReading {
    long long us;
    long k;
    size_t stroke;
    const char* phase;
    double command[6], feedback[6], ref[3], actual[3], dz, maxJoint;
    double axisZ[6]; // 只替换一个轴，估算其对模型 Z 的影响，不是故障判定
};

namespace drawlog {
constexpr size_t drawingLimit = 250000;
constexpr size_t checkLimit = 20000;

struct Record {
    char mode;
    double speedMmS, distanceMm;
    bool demo, truncated = false, completed = false;
    long long firstUs = 0;
    std::deque<DrawReading> rows;
    Record(char m, double speed, double distance, bool simulated)
        : mode(m), speedMmS(speed), distanceMm(distance), demo(simulated) {}

    void append(const DrawReading& r) {
        if (rows.empty()) firstUs = r.us;
        if (rows.size() >= (mode == 'D' ? drawingLimit : checkLimit)) {
            rows.pop_front();
            truncated = true;
        }
        rows.push_back(r);
    }

    std::string filename() const {
        std::ostringstream name;
        name << "draw_trace";
        if (mode != 'D') name << '_' << mode << '_' << distanceMm << "mm_" << speedMmS << "mmps";
        return name.str() + (truncated ? "_tail.csv" : ".csv");
    }

    // 下载与落盘共用同一个 CSV 编码器。每次最多格式化 128 行，不复制整份长记录。
    std::string chunk(size_t& next) const {
        std::ostringstream out;
        if (next == 0) {
            out << "mode,t_ms,stroke,k,phase,Xcmd_mm,Ycmd_mm,Zcmd_mm,Xfb_mm,Yfb_mm,Zfb_mm,dZ_mm";
            for (const char* key : {"qcmd_deg_","qfb_deg_","single_axis_dZ_mm_"})
                for (int j = 1; j <= 6; ++j) out << "," << key << j;
            out << ",source";
            if (mode != 'D') out << ",requested_speed_mm_s,check_distance_mm";
            out << '\n';
        }
        out << std::fixed << std::setprecision(7);
        const size_t end = (std::min)(next + 128, rows.size());
        for (; next < end; ++next) {
            const DrawReading& r = rows[next];
            out << mode << ',' << (r.us-firstUs)/1000.0 << ',' << r.stroke << ',' << r.k << ',' << r.phase;
            for (double x : r.ref) out << ',' << x;
            for (double x : r.actual) out << ',' << x;
            out << ',' << r.dz;
            for (double q : r.command) out << ',' << q;
            for (double q : r.feedback) out << ',' << q;
            for (double z : r.axisZ) out << ',' << z;
            out << (demo ? ",demo" : ",ethercat");
            if (mode != 'D') out << ',' << speedMmS << ',' << distanceMm;
            out << '\n';
        }
        return out.str();
    }
};

// 固定在运行目录，置于静态网页目录之外。预留至少 512 MiB，旧记录不自动删除。
inline bool prepareDirectory(size_t count) {
    const unsigned long long required = 512ULL*1024*1024 + (count+1)*1024ULL;
#ifdef _WIN32
    if (_mkdir("draw_traces") != 0 && errno != EEXIST) return false;
    ULARGE_INTEGER available;
    return GetDiskFreeSpaceExA("draw_traces", &available, nullptr, nullptr) && available.QuadPart >= required;
#else
    if (mkdir("draw_traces", 0755) != 0 && errno != EEXIST) return false;
    struct stat st;
    struct statvfs fs;
    return lstat("draw_traces", &st) == 0 && S_ISDIR(st.st_mode) &&
           statvfs("draw_traces", &fs) == 0 &&
           static_cast<unsigned long long>(fs.f_bavail)*fs.f_frsize >= required;
#endif
}

inline std::string save(const Record& r) {
    if (!prepareDirectory(r.rows.size())) return "";
    const std::time_t now = std::time(nullptr);
    std::tm local = {};
#ifdef _WIN32
    if (localtime_s(&local, &now)) return "";
#else
    if (!localtime_r(&now, &local)) return "";
#endif
    char stamp[32];
    if (!std::strftime(stamp,sizeof(stamp),"%Y%m%d-%H%M%S",&local)) return "";
    const std::string base = std::string("draw_traces/") + stamp + (r.demo ? "-demo-" : "-ethercat-")
                           + std::to_string(r.firstUs) + (r.completed ? "-complete-" : "-partial-");
    // 独占创建临时文件。仅在完整关闭后发布 CSV，重名时保留旧文件。
    const std::string temp = base + r.filename() + ".part";
    FILE* f = std::fopen(temp.c_str(), "wbx");
    if (!f) return "";
    bool ok = true;
    try {
        size_t next = 0;
        while (next < r.rows.size() && ok) {
            const std::string data = r.chunk(next);
            ok = std::fwrite(data.data(),1,data.size(),f) == data.size();
        }
    } catch (...) { ok = false; }
    if (std::fclose(f) != 0 || !ok) return "";
    for (int i = 0; i < 100; ++i) {
        const std::string path = base + (i ? std::to_string(i) + "-" : "") + r.filename();
#ifdef _WIN32
        if (MoveFileA(temp.c_str(),path.c_str())) return path;
        const DWORD error = GetLastError();
        if (error != ERROR_ALREADY_EXISTS && error != ERROR_FILE_EXISTS) break;
#else
        if (link(temp.c_str(),path.c_str()) == 0) {
            unlink(temp.c_str());
            return path;
        }
        if (errno != EEXIST) break;
#endif
    }
    return "";
}

using Snapshot = std::shared_ptr<const Record>;

// 一份在写，一份可排队。慢盘或失败不阻塞运动线程，网页仍可下载最近一次的内存副本。
class Store {
    std::mutex lock;
    std::condition_variable wake;
    Snapshot current, pending;
    std::string state;
    bool quitting = false;
    std::thread writer;

    void run() {
        for (;;) {
            Snapshot job;
            {
                std::unique_lock<std::mutex> guard(lock);
                wake.wait(guard,[this]{return quitting || pending;});
                if (!pending) return;
                job.swap(pending);
            }
            std::string path;
            try { path = save(*job); } catch (...) { path.clear(); }
            if (path.empty()) std::fprintf(stderr,"[绘画记录] 自动保存失败，请及时下载 CSV\n");
            std::lock_guard<std::mutex> guard(lock);
            if (job == current) state = path.empty() ? "未能归档，请在下一次开始前下载 CSV" : "已保存到 " + path;
        }
    }
public:
    // 在主线程切换到实时调度前创建普通优先级的写盘线程。
    void start() {
        try { writer = std::thread(&Store::run,this); }
        catch (const std::system_error&) { std::fprintf(stderr,"[绘画记录] 写盘线程启动失败\n"); }
    }
    ~Store() {
        {
            std::lock_guard<std::mutex> guard(lock);
            quitting = true;
        }
        wake.notify_one();
        if (writer.joinable()) writer.join();
    }
    void begin() {
        Snapshot old;
        std::lock_guard<std::mutex> guard(lock);
        old.swap(current);
        state = "本轮采集中，结束后可下载";
    }
    void publish(Snapshot data) {
        std::lock_guard<std::mutex> guard(lock);
        if (data->rows.empty()) {
            state = "本轮没有笔内数据";
            return;
        }
        current = data;
        if (!writer.joinable() || pending) {
            state = "归档暂不可用，请在下一次开始前下载 CSV";
            std::fprintf(stderr,"[绘画记录] %s\n",state.c_str());
            return;
        }
        pending = data;
        state = "归档中，请等待保存完成再退出程序";
        wake.notify_one();
    }
    Snapshot latest() {
        std::lock_guard<std::mutex> guard(lock);
        return current;
    }
    std::string status() {
        std::lock_guard<std::mutex> guard(lock);
        if (!current) return state;
        return (current->truncated ? "已截断，仅保留末尾 " : "已记录 ") +
               std::to_string(current->rows.size()) + " 条。" + state;
    }
};
} // namespace drawlog
