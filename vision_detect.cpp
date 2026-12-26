#include "vision_detect.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

#ifndef HAVE_VISION
#define HAVE_VISION 0
#endif

#if HAVE_VISION
#include "MvCameraControl.h"
#include <opencv2/opencv.hpp>
#include <cstring>
#include <mutex>
#include <vector>
#endif

VisionCalibration::VisionCalibration()
    : valid(false), capture_x(0.0), capture_y(0.0), capture_z(0.0), camera_index(0) {
    for (int i = 0; i < 9; i++) h[i] = 0.0;
    h[8] = 1.0;
}

VisionResult::VisionResult()
    : ok(false), shape(VISION_SHAPE_ANY), pu(0.0), pv(0.0), radius(0.0),
      target_x(0.0), target_y(0.0), dx(0.0), dy(0.0) {
}

struct VisionDetector::Impl {
#if HAVE_VISION
    std::mutex mutex;
    MV_CC_DEVICE_INFO_LIST devices;
    void* handle;
    std::vector<unsigned char> buffer;
    bool inited;
    Impl() : handle(NULL), inited(false) {
        std::memset(&devices, 0, sizeof(devices));
    }
    ~Impl() {
        if (handle != NULL) {
            MV_CC_StopGrabbing(handle);
            MV_CC_DestroyHandle(handle);
            handle = NULL;
        }
    }
#else
    int dummy;
    Impl() : dummy(0) {}
#endif
};

VisionDetector::VisionDetector()
    : impl_(new Impl()), demo_mode_(false), ready_(false) {
}

VisionDetector::~VisionDetector() {
    delete impl_;
}

void VisionDetector::setDemoMode(bool demo) {
    demo_mode_ = demo;
    ready_ = false;
    last_error_.clear();
}

VisionDetector& visionDetector() {
    static VisionDetector detector;
    return detector;
}

const char* VisionDetector::shapeName(int shape) {
    switch (shape) {
        case VISION_SHAPE_CIRCLE: return "CIRCLE";
        case VISION_SHAPE_RECT: return "RECT";
        case VISION_SHAPE_TRAPEZOID: return "TRAPEZOID";
        default: return "NONE";
    }
}

static std::string trimText(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) b++;
    size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) e--;
    return s.substr(b, e - b);
}

bool VisionDetector::loadCalibration(const char* path) {
    calibration_ = VisionCalibration();
    std::ifstream in(path);
    if (!in) {
        last_error_ = std::string("未找到标定文件 ") + (path ? path : "");
        return false;
    }

    VisionCalibration parsed;
    double validValue = 0.0;
    std::string line;
    while (std::getline(in, line)) {
        line = trimText(line);
        if (line.empty() || line[0] == '#') continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = trimText(line.substr(0, eq));
        std::string valueText = trimText(line.substr(eq + 1));
        char* end = NULL;
        double value = std::strtod(valueText.c_str(), &end);
        if (end == valueText.c_str()) continue;

        if (key == "valid") validValue = value;
        else if (key == "h00") parsed.h[0] = value;
        else if (key == "h01") parsed.h[1] = value;
        else if (key == "h02") parsed.h[2] = value;
        else if (key == "h10") parsed.h[3] = value;
        else if (key == "h11") parsed.h[4] = value;
        else if (key == "h12") parsed.h[5] = value;
        else if (key == "h20") parsed.h[6] = value;
        else if (key == "h21") parsed.h[7] = value;
        else if (key == "h22") parsed.h[8] = value;
        else if (key == "capture_x") parsed.capture_x = value;
        else if (key == "capture_y") parsed.capture_y = value;
        else if (key == "capture_z") parsed.capture_z = value;
        else if (key == "camera_index") parsed.camera_index = (int)value;
    }

    bool finite = true;
    for (int i = 0; i < 9; i++) finite = finite && std::isfinite(parsed.h[i]);
    finite = finite && std::isfinite(parsed.capture_x) && std::isfinite(parsed.capture_y)
             && std::isfinite(parsed.capture_z);
    if (validValue == 1.0 && finite) {
        parsed.valid = true;
        calibration_ = parsed;
        last_error_.clear();
        return true;
    }
    calibration_ = VisionCalibration();
    last_error_ = std::string("标定未启用或矩阵无效: ") + (path ? path : "");
    return false;
}

bool VisionDetector::calibrated() const {
    return demo_mode_ || calibration_.valid;
}

bool VisionDetector::pixelToWorld(double pu, double pv, double& x, double& y) const {
    if (calibration_.valid) {
        const double* h = calibration_.h;
        double denom = h[6] * pu + h[7] * pv + h[8];
        if (std::fabs(denom) < 1e-12) return false;
        x = (h[0] * pu + h[1] * pv + h[2]) / denom;
        y = (h[3] * pu + h[4] * pv + h[5]) / denom;
        return std::isfinite(x) && std::isfinite(y);
    }
    if (demo_mode_) {
        // 演示专用合成映射与旧机器参数无关：中心附近位移约 0.19mm/px。
        x = (pv - 300.0) * 0.00019;
        y = 0.3575 - (pu - 400.0) * 0.00019;
        return true;
    }
    return false;
}

bool VisionDetector::init() {
#if HAVE_VISION
    if (demo_mode_) {
        ready_ = true;
        last_error_.clear();
        return true;
    }
    if (ready_) return true;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->inited) {
        ready_ = true;
        return true;
    }
    std::memset(&impl_->devices, 0, sizeof(impl_->devices));
    int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &impl_->devices);
    if (ret != MV_OK || impl_->devices.nDeviceNum == 0) {
        last_error_ = "未找到海康相机，请检查相机供电、网线/USB和MVS驱动";
        return false;
    }
    int index = calibration_.camera_index;
    if (index < 0 || index >= (int)impl_->devices.nDeviceNum) {
        last_error_ = "vision_calib.txt中的camera_index超出枚举到的相机数量";
        return false;
    }
    ret = MV_CC_CreateHandle(&impl_->handle, impl_->devices.pDeviceInfo[index]);
    if (ret != MV_OK) {
        char errmsg[256];
        snprintf(errmsg, sizeof(errmsg), "CreateHandle失败，错误码: 0x%08x", ret);
        last_error_ = errmsg;
        impl_->handle = NULL;
        return false;
    }
    ret = MV_CC_OpenDevice(impl_->handle);
    if (ret != MV_OK) {
        char errmsg[256];
        snprintf(errmsg, sizeof(errmsg), "OpenDevice失败，错误码: 0x%08x", ret);
        last_error_ = errmsg;
        MV_CC_DestroyHandle(impl_->handle);
        impl_->handle = NULL;
        return false;
    }
    ret = MV_CC_SetEnumValue(impl_->handle, "TriggerMode", 0);
    if (ret != MV_OK) {
        char errmsg[256];
        snprintf(errmsg, sizeof(errmsg), "SetEnumValue(TriggerMode)失败，错误码: 0x%08x", ret);
        last_error_ = errmsg;
        MV_CC_DestroyHandle(impl_->handle);
        impl_->handle = NULL;
        return false;
    }
    ret = MV_CC_StartGrabbing(impl_->handle);
    if (ret != MV_OK) {
        char errmsg[256];
        snprintf(errmsg, sizeof(errmsg), "StartGrabbing失败，错误码: 0x%08x", ret);
        last_error_ = errmsg;
        MV_CC_DestroyHandle(impl_->handle);
        impl_->handle = NULL;
        return false;
    }
    impl_->buffer.assign(40 * 1024 * 1024, 0);
    impl_->inited = true;
    ready_ = true;
    last_error_.clear();
    return true;
#else
    if (demo_mode_) {
        ready_ = true;
        last_error_.clear();
        return true;
    }
    ready_ = false;
    last_error_ = "本二进制未编译相机支持：真机请按《VISION_DEPLOY.md》使用 -DHAVE_VISION=1 编译";
    return false;
#endif
}

#if HAVE_VISION
namespace {

const int IMG_W = 800;
const int IMG_H = 600;

double angleCos(const cv::Point& a, const cv::Point& b, const cv::Point& c) {
    cv::Point2f v1((float)(a.x - b.x), (float)(a.y - b.y));
    cv::Point2f v2((float)(c.x - b.x), (float)(c.y - b.y));
    double dot = v1.x * v2.x + v1.y * v2.y;
    double n1 = std::sqrt(v1.x * v1.x + v1.y * v1.y);
    double n2 = std::sqrt(v2.x * v2.x + v2.y * v2.y);
    if (n1 < 1e-6 || n2 < 1e-6) return 1.0;
    return dot / (n1 * n2);
}

bool nearlyParallel(const cv::Point2f& v1, const cv::Point2f& v2, double tol) {
    double dot = v1.x * v2.x + v1.y * v2.y;
    double n1 = std::sqrt(v1.x * v1.x + v1.y * v1.y);
    double n2 = std::sqrt(v2.x * v2.x + v2.y * v2.y);
    if (n1 < 1e-6 || n2 < 1e-6) return false;
    return std::fabs(dot / (n1 * n2)) > tol;
}

bool detectCircle(const cv::Mat& image, cv::Vec3f& best) {
    cv::Mat gray, blur;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::medianBlur(gray, blur, 7);
    std::vector<cv::Vec3f> circles;
    cv::HoughCircles(blur, circles, cv::HOUGH_GRADIENT, 1.2, IMG_H / 6.0, 120, 30, 20, 300);
    if (circles.empty()) return false;
    best = circles[0];
    for (size_t i = 1; i < circles.size(); i++) {
        if (circles[i][2] > best[2]) best = circles[i];
    }
    return true;
}

bool bestQuadByKind(const cv::Mat& image, bool wantTrapezoid, cv::Point2f& center) {
    cv::Mat gray, blur, binary;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blur, cv::Size(7, 7), 0);
    cv::threshold(blur, binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    double whiteRatio = (double)cv::countNonZero(binary) / (double)(binary.rows * binary.cols);
    if (whiteRatio > 0.6) cv::bitwise_not(binary, binary);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::morphologyEx(binary, binary, cv::MORPH_OPEN, kernel, cv::Point(-1, -1), 1);
    cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel, cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    double bestArea = 0.0;
    bool found = false;
    for (size_t ci = 0; ci < contours.size(); ci++) {
        const std::vector<cv::Point>& cnt = contours[ci];
        double area = cv::contourArea(cnt);
        if (area < 2500.0) continue;
        double peri = cv::arcLength(cnt, true);
        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 0.02 * peri, true);
        if ((int)approx.size() != 4 || !cv::isContourConvex(approx)) continue;

        double maxCos = 0.0;
        for (int i = 0; i < 4; i++) {
            const cv::Point& p0 = approx[(i + 3) % 4];
            const cv::Point& p1 = approx[i];
            const cv::Point& p2 = approx[(i + 1) % 4];
            maxCos = std::max(maxCos, std::fabs(angleCos(p0, p1, p2)));
        }

        if (!wantTrapezoid && maxCos > 0.25) continue;
        if (wantTrapezoid) {
            if (maxCos <= 0.25) continue;
            cv::Point2f v01((float)(approx[1].x - approx[0].x), (float)(approx[1].y - approx[0].y));
            cv::Point2f v12((float)(approx[2].x - approx[1].x), (float)(approx[2].y - approx[1].y));
            cv::Point2f v23((float)(approx[3].x - approx[2].x), (float)(approx[3].y - approx[2].y));
            cv::Point2f v30((float)(approx[0].x - approx[3].x), (float)(approx[0].y - approx[3].y));
            bool pA = nearlyParallel(v01, v23, 0.95);
            bool pB = nearlyParallel(v12, v30, 0.95);
            if (!((pA && !pB) || (!pA && pB))) continue;
        }

        cv::Moments m = cv::moments(cnt);
        if (std::fabs(m.m00) < 1e-6) continue;
        if (area > bestArea) {
            bestArea = area;
            center = cv::Point2f((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));
            found = true;
        }
    }
    return found;
}

}  // namespace
#endif

bool VisionDetector::detect(int desired_shape, VisionResult& out) {
    out = VisionResult();
    if (demo_mode_) {
        ready_ = true;
        out.ok = true;
        out.shape = (desired_shape == VISION_SHAPE_RECT || desired_shape == VISION_SHAPE_TRAPEZOID)
                        ? desired_shape
                        : VISION_SHAPE_CIRCLE;
        out.pu = 430.0;
        out.pv = 318.0;
        out.radius = (out.shape == VISION_SHAPE_CIRCLE) ? 55.0 : 0.0;
        if (pixelToWorld(out.pu, out.pv, out.target_x, out.target_y)) {
            out.dx = out.target_x - calibration_.capture_x;
            out.dy = out.target_y - calibration_.capture_y;
        }
        return true;
    }

#if !HAVE_VISION
    out.error = "本二进制未编译相机支持：请使用 -DHAVE_VISION=1 及 MVS/OpenCV 依赖重新编译";
    last_error_ = out.error;
    return false;
#else
    if (!init()) {
        out.error = last_error_;
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->handle) {
        out.error = "相机句柄为空";
        last_error_ = out.error;
        return false;
    }
    printf("[DEBUG] 取图前句柄: %p, inited=%d\n", impl_->handle, impl_->inited);
    MV_FRAME_OUT_INFO_EX info;
    std::memset(&info, 0, sizeof(info));
    int ret = MV_CC_GetImageForBGR(impl_->handle, impl_->buffer.data(),
                                   (unsigned int)impl_->buffer.size(), &info, 5000);
    if (ret != MV_OK) {
        char errmsg[256];
        snprintf(errmsg, sizeof(errmsg), "相机取图失败，错误码: 0x%08x", ret);
        out.error = errmsg;
        last_error_ = out.error;
        return false;
    }
    cv::Mat src((int)info.nHeight, (int)info.nWidth, CV_8UC3, impl_->buffer.data());
    if (src.empty()) {
        out.error = "相机返回空图像";
        last_error_ = out.error;
        return false;
    }
    cv::Mat image;
    cv::resize(src, image, cv::Size(IMG_W, IMG_H));

    bool found = false;
    if (desired_shape == VISION_SHAPE_CIRCLE) {
        cv::Vec3f c;
        found = detectCircle(image, c);
        if (found) {
            out.shape = VISION_SHAPE_CIRCLE;
            out.pu = c[0];
            out.pv = c[1];
            out.radius = c[2];
        }
    } else if (desired_shape == VISION_SHAPE_RECT) {
        cv::Point2f c;
        found = bestQuadByKind(image, false, c);
        if (found) {
            out.shape = VISION_SHAPE_RECT;
            out.pu = c.x;
            out.pv = c.y;
        }
    } else if (desired_shape == VISION_SHAPE_TRAPEZOID) {
        cv::Point2f c;
        found = bestQuadByKind(image, true, c);
        if (found) {
            out.shape = VISION_SHAPE_TRAPEZOID;
            out.pu = c.x;
            out.pv = c.y;
        }
    } else {
        cv::Vec3f c;
        found = detectCircle(image, c);
        if (found) {
            out.shape = VISION_SHAPE_CIRCLE;
            out.pu = c[0];
            out.pv = c[1];
            out.radius = c[2];
        } else {
            cv::Point2f center;
            found = bestQuadByKind(image, false, center);
            if (found) {
                out.shape = VISION_SHAPE_RECT;
                out.pu = center.x;
                out.pv = center.y;
            } else {
                found = bestQuadByKind(image, true, center);
                if (found) {
                    out.shape = VISION_SHAPE_TRAPEZOID;
                    out.pu = center.x;
                    out.pv = center.y;
                }
            }
        }
    }
    if (!found) {
        out.error = "未识别到物料（圆/矩形/梯形）";
        last_error_ = out.error;
        return false;
    }

    out.ok = true;
    if (pixelToWorld(out.pu, out.pv, out.target_x, out.target_y)) {
        out.dx = out.target_x - calibration_.capture_x;
        out.dy = out.target_y - calibration_.capture_y;
    } else {
        out.error = "已识别像素中心，但标定未启用：只能看像素，不能自动对中";
    }
    last_error_.clear();
    return true;
#endif
}
