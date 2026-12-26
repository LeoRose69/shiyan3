#ifndef VISION_DETECT_H
#define VISION_DETECT_H

#include <string>

// 末端相机识别模块。
// 真实模式需要编译宏 HAVE_VISION=1，并链接海康 MVS 与 OpenCV；
// 未定义该宏时本模块只提供演示假检测，网页和运动代码仍可正常编译。
enum VisionShape {
    VISION_SHAPE_ANY = 0,
    VISION_SHAPE_CIRCLE = 1,
    VISION_SHAPE_RECT = 2,
    VISION_SHAPE_TRAPEZOID = 3
};

struct VisionCalibration {
    bool valid;
    double h[9];              // 像素 (pu,pv) -> 目标 TCP XY 的单应性矩阵
    double capture_x;         // 标定时 TCP 的 X/Y/Z，仅作记录与状态提示
    double capture_y;
    double capture_z;
    int camera_index;
    VisionCalibration();
};

struct VisionResult {
    bool ok;
    int shape;
    double pu;                // 物料中心像素坐标，图像统一缩放为 800x600
    double pv;
    double radius;            // 圆形物料半径像素；非圆形为 0
    double target_x;          // 标定通过时，吸盘/TCP 应到达的基坐标系 XY（米）
    double target_y;
    double dx;                // 相对标定拍照 TCP 的位移，仅供显示；运动层会按当前 TCP 重算
    double dy;
    std::string error;
    VisionResult();
};

class VisionDetector {
public:
    VisionDetector();
    ~VisionDetector();

    void setDemoMode(bool demo);
    bool demoMode() const { return demo_mode_; }

    // 从文本文件读取单应性标定。格式见 vision_calib.example.txt。
    bool loadCalibration(const char* path);
    bool calibrated() const;
    VisionCalibration calibration() const { return calibration_; }

    // 打开相机（真实模式）或置为演示可用状态。失败不退出机器人程序。
    bool init();
    bool ready() const { return ready_; }
    const std::string& lastError() const { return last_error_; }

    // 抓取一帧并识别。desired_shape 为 VISION_SHAPE_*；ANY 时按圆→矩形→梯形顺序。
    bool detect(int desired_shape, VisionResult& out);

    // 像素转目标 TCP XY。未标定（真实模式）返回 false；演示模式使用合成映射。
    bool pixelToWorld(double pu, double pv, double& x, double& y) const;

    static const char* shapeName(int shape);

private:
    VisionDetector(const VisionDetector&);
    VisionDetector& operator=(const VisionDetector&);

    struct Impl;
    Impl* impl_;
    bool demo_mode_;
    bool ready_;
    VisionCalibration calibration_;
    std::string last_error_;
};

VisionDetector& visionDetector();

#endif
