
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <sys/select.h>
#include <fcntl.h>
#include <errno.h>
#include <iostream>
#include <string>
#include <vector>
#include <chrono>
#include <cmath>

#include "MvCameraControl.h"
#include <opencv2/opencv.hpp>

using namespace std;
using namespace cv;

static const int WIN_W = 800;
static const int WIN_H = 600;
static const double WIN_CENTER_U = WIN_W / 2.0;
static const double WIN_CENTER_V = WIN_H / 2.0;

#define CAPTURE_TCP_X  (-0.0375)
#define CAPTURE_TCP_Y  (-0.4555)
#define CAPTURE_TCP_Z  ( 0.3094)

#define USE_HOMOGRAPHY 1

#define AFF_A_XU   ( 2.75751055e-07)
#define AFF_B_XV   ( 1.80796041e-04)
#define AFF_C_YU   (-1.95638425e-04)
#define AFF_D_YV   ( 1.32253667e-06)
#define AFF_OFF_X  (-0.123765719)
#define AFF_OFF_Y  ( 0.045974768)

#define H00 (-1.91398600e-06)
#define H01 ( 1.89101383e-04)
#define H02 (-2.15120714e-01)

#define H10 (-1.97851782e-04)
#define H11 ( 2.90923521e-05)
#define H12 (-3.32844851e-01)

#define H20 ( 1.34973754e-05)
#define H21 (-6.93839004e-05)
#define H22 ( 1.00000000e+00)

static inline void pixelToWorldByH(double pu, double pv, double &xw, double &yw)
{
    double denom = H20 * pu + H21 * pv + H22;
    xw = (H00 * pu + H01 * pv + H02) / denom;
    yw = (H10 * pu + H11 * pv + H12) / denom;
}

static inline void calcAndPrintMove(double pu, double pv, const char* tag)
{
    double du = pu - WIN_CENTER_U;
    double dv = pv - WIN_CENTER_V;

#if USE_HOMOGRAPHY
    double x_tar = 0.0, y_tar = 0.0;
    pixelToWorldByH(pu, pv, x_tar, y_tar);

    double dx = x_tar - CAPTURE_TCP_X;
    double dy = y_tar - CAPTURE_TCP_Y;

    printf("\n========== Homography 相对MOVEL (%s) ==========\n", tag);
    printf("像素坐标 pu,pv : (%.1f, %.1f)\n", pu, pv);
    printf("目标世界 X,Y   : (%.5f, %.5f)\n", x_tar, y_tar);
    printf("初始世界 X,Y   : (%.5f, %.5f)\n", (double)CAPTURE_TCP_X, (double)CAPTURE_TCP_Y);
    printf("相对位移 dx,dy : (%.5f, %.5f)\n", dx, dy);
    printf(">>> 建议指令: MOVEL %.5f %.5f 0\n", dx, dy);
    printf("=============================================\n");
#else
    double dx = AFF_A_XU * du + AFF_B_XV * dv + AFF_OFF_X;
    double dy = AFF_C_YU * du + AFF_D_YV * dv + AFF_OFF_Y;

    printf("\n========== 仿射 相对MOVEL (%s) ==========\n", tag);
    printf("像素坐标 pu,pv : (%.1f, %.1f)\n", pu, pv);
    printf("像素偏差 du,dv : (%.1f, %.1f)\n", du, dv);
    printf("相对位移 dx,dy : (%.5f, %.5f)\n", dx, dy);
    printf(">>> 建议指令: MOVEL %.5f %.5f 0\n", dx, dy);
    printf("========================================\n");
#endif
}

static void onMouse(int event, int x, int y, int, void*)
{
    if (event != cv::EVENT_LBUTTONDOWN) return;
    calcAndPrintMove((double)x, (double)y, "MouseClick");
}

static bool pollCommandLine(std::string& outLine)
{
    outLine.clear();

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(STDIN_FILENO, &rfds);

    timeval tv;
    tv.tv_sec = 0;
    tv.tv_usec = 0;

    int ret = select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv);
    if (ret <= 0) return false;
    if (!FD_ISSET(STDIN_FILENO, &rfds)) return false;

    static std::string buffer;
    char tmp[256];
    ssize_t n = read(STDIN_FILENO, tmp, sizeof(tmp));
    if (n <= 0) return false;

    buffer.append(tmp, tmp + n);

    size_t pos = buffer.find('\n');
    if (pos == std::string::npos) return false;

    outLine = buffer.substr(0, pos);
    if (!outLine.empty() && outLine.back() == '\r') outLine.pop_back();

    buffer.erase(0, pos + 1);
    return true;
}

// ====== Circle detect (UNCHANGED) ======
static bool detectBestCircle(const cv::Mat& bgr800x600, cv::Vec3f& bestCircle)
{
    cv::Mat gray, blurImg;
    cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
    cv::medianBlur(gray, blurImg, 7);

    std::vector<cv::Vec3f> circles;
    cv::HoughCircles(
        blurImg,
        circles,
        cv::HOUGH_GRADIENT,
        1.2,
        WIN_H / 6.0,
        120,
        30,
        20, 300
    );

    if (circles.empty()) return false;

    int bestIdx = 0;
    for (int i = 1; i < (int)circles.size(); ++i)
        if (circles[i][2] > circles[bestIdx][2]) bestIdx = i;

    bestCircle = circles[bestIdx];
    return true;
}

static inline void drawCircleOverlay(cv::Mat& img, const cv::Vec3f& c)
{
    cv::Point center(cvRound(c[0]), cvRound(c[1]));
    int radius = cvRound(c[2]);

    cv::circle(img, center, radius, cv::Scalar(0,255,0), 2);
    cv::drawMarker(img, center, cv::Scalar(0,255,0), cv::MARKER_CROSS, 24, 2);

    char buf[128];
    snprintf(buf, sizeof(buf), "CIRCLE C:(%.0f,%.0f) r=%.0f", c[0], c[1], c[2]);
    cv::putText(img, buf, cv::Point(center.x + 10, center.y - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0,255,0), 2);
}

// ====== Rectangle detect (only when circle fails) ======
static inline double angleCos(const cv::Point& a, const cv::Point& b, const cv::Point& c)
{
    cv::Point2f v1((float)(a.x - b.x), (float)(a.y - b.y));
    cv::Point2f v2((float)(c.x - b.x), (float)(c.y - b.y));
    double dot = v1.x*v2.x + v1.y*v2.y;
    double n1 = std::sqrt(v1.x*v1.x + v1.y*v1.y);
    double n2 = std::sqrt(v2.x*v2.x + v2.y*v2.y);
    if (n1 < 1e-6 || n2 < 1e-6) return 1.0;
    return dot / (n1*n2);
}

static bool detectBestRect(const cv::Mat& bgr800x600, std::vector<cv::Point>& bestQuad, cv::Point2f& bestCenter)
{
    cv::Mat gray, blurImg, binImg;

    cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blurImg, cv::Size(7,7), 0);

    cv::threshold(blurImg, binImg, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

    // ensure foreground is white-ish
    double whiteRatio = (double)cv::countNonZero(binImg) / (double)(binImg.rows * binImg.cols);
    if (whiteRatio > 0.6) cv::bitwise_not(binImg, binImg);

    cv::Mat k = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5,5));
    cv::morphologyEx(binImg, binImg, cv::MORPH_OPEN, k, cv::Point(-1,-1), 1);
    cv::morphologyEx(binImg, binImg, cv::MORPH_CLOSE, k, cv::Point(-1,-1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binImg, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return false;

    const double MIN_AREA = 2500.0;
    double bestArea = 0.0;

    for (auto& cnt : contours)
    {
        double area = cv::contourArea(cnt);
        if (area < MIN_AREA) continue;

        double peri = cv::arcLength(cnt, true);
        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 0.02 * peri, true);

        if ((int)approx.size() != 4) continue;
        if (!cv::isContourConvex(approx)) continue;

        double maxAbsCos = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            const cv::Point& p0 = approx[(i+3)%4];
            const cv::Point& p1 = approx[i];
            const cv::Point& p2 = approx[(i+1)%4];
            maxAbsCos = std::max(maxAbsCos, std::abs(angleCos(p0, p1, p2)));
        }
        if (maxAbsCos > 0.25) continue;

        cv::Moments m = cv::moments(cnt);
        if (std::abs(m.m00) < 1e-6) continue;
        cv::Point2f center((float)(m.m10/m.m00), (float)(m.m01/m.m00));

        if (area > bestArea)
        {
            bestArea = area;
            bestQuad = approx;
            bestCenter = center;
        }
    }

    return bestArea > 0.0;
}

static inline void drawRectOverlay(cv::Mat& img, const std::vector<cv::Point>& quad, const cv::Point2f& center)
{
    if (quad.size() == 4)
    {
        const cv::Point* pts = quad.data();
        int n = 4;
        cv::polylines(img, &pts, &n, 1, true, cv::Scalar(0,255,0), 2);
    }
    cv::drawMarker(img, center, cv::Scalar(0,255,0), cv::MARKER_CROSS, 24, 2);

    char buf[128];
    snprintf(buf, sizeof(buf), "RECT C:(%.0f,%.0f)", center.x, center.y);
    cv::putText(img, buf, cv::Point((int)center.x + 10, (int)center.y - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0,255,0), 2);
}



// ====== Trapezoid detect (only when circle & rect fail) ======
// 定义：四边形且“仅一对对边近似平行”，排除矩形/平行四边形
static inline bool isNearlyParallel(const cv::Point2f& v1, const cv::Point2f& v2, double cosTol)
{
    double dot = v1.x*v2.x + v1.y*v2.y;
    double n1 = std::sqrt(v1.x*v1.x + v1.y*v1.y);
    double n2 = std::sqrt(v2.x*v2.x + v2.y*v2.y);
    if (n1 < 1e-6 || n2 < 1e-6) return false;
    double c = dot / (n1*n2);
    return std::abs(c) > cosTol; // 平行/反平行
}

static bool detectBestTrapezoid(const cv::Mat& bgr800x600, std::vector<cv::Point>& bestQuad, cv::Point2f& bestCenter)
{
    // 预处理流程保持与矩形检测一致（不改变你的思路/阈值风格）
    cv::Mat gray, blurImg, binImg;

    cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blurImg, cv::Size(7,7), 0);

    cv::threshold(blurImg, binImg, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

    double whiteRatio = (double)cv::countNonZero(binImg) / (double)(binImg.rows * binImg.cols);
    if (whiteRatio > 0.6) cv::bitwise_not(binImg, binImg);

    cv::Mat k = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5,5));
    cv::morphologyEx(binImg, binImg, cv::MORPH_OPEN, k, cv::Point(-1,-1), 1);
    cv::morphologyEx(binImg, binImg, cv::MORPH_CLOSE, k, cv::Point(-1,-1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binImg, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return false;

    const double MIN_AREA = 2500.0; // 与矩形一致
    double bestArea = 0.0;

    for (auto& cnt : contours)
    {
        double area = cv::contourArea(cnt);
        if (area < MIN_AREA) continue;

        double peri = cv::arcLength(cnt, true);
        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 0.02 * peri, true);

        if ((int)approx.size() != 4) continue;
        if (!cv::isContourConvex(approx)) continue;

        // 排除“矩形”（与矩形同样的直角判定）
        double maxAbsCos = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            const cv::Point& p0 = approx[(i+3)%4];
            const cv::Point& p1 = approx[i];
            const cv::Point& p2 = approx[(i+1)%4];
            maxAbsCos = std::max(maxAbsCos, std::abs(angleCos(p0, p1, p2)));
        }
        if (maxAbsCos <= 0.25) continue; // 太像矩形就跳过（矩形已在上一层识别）

        // 平行判定：仅存在一对对边近似平行
        cv::Point2f v01((float)(approx[1].x-approx[0].x), (float)(approx[1].y-approx[0].y));
        cv::Point2f v12((float)(approx[2].x-approx[1].x), (float)(approx[2].y-approx[1].y));
        cv::Point2f v23((float)(approx[3].x-approx[2].x), (float)(approx[3].y-approx[2].y));
        cv::Point2f v30((float)(approx[0].x-approx[3].x), (float)(approx[0].y-approx[3].y));

        bool p01_23 = isNearlyParallel(v01, v23, 0.95);
        bool p12_30 = isNearlyParallel(v12, v30, 0.95);

        // 梯形：恰好一对对边平行
        if (!((p01_23 && !p12_30) || (!p01_23 && p12_30))) continue;

        cv::Moments m = cv::moments(cnt);
        if (std::abs(m.m00) < 1e-6) continue;
        cv::Point2f center((float)(m.m10/m.m00), (float)(m.m01/m.m00));

        if (area > bestArea)
        {
            bestArea = area;
            bestQuad = approx;
            bestCenter = center;
        }
    }

    return bestArea > 0.0;
}

static inline void drawTrapezoidOverlay(cv::Mat& img, const std::vector<cv::Point>& quad, const cv::Point2f& center)
{
    if (quad.size() == 4)
    {
        const cv::Point* pts = quad.data();
        int n = 4;
        cv::polylines(img, &pts, &n, 1, true, cv::Scalar(0,255,0), 2);
    }
    cv::drawMarker(img, center, cv::Scalar(0,255,0), cv::MARKER_CROSS, 24, 2);

    char buf[128];
    snprintf(buf, sizeof(buf), "TRAPEZOID C:(%.0f,%.0f)", center.x, center.y);
    cv::putText(img, buf, cv::Point((int)center.x + 10, (int)center.y - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0,255,0), 2);
}

int main()
{
    printf("===== 相机常开 + 点击取点 + start触发一次识别(约1s) =====\n");
#if USE_HOMOGRAPHY
    printf("坐标模型：Homography\n");
#else
    printf("坐标模型：Affine\n");
#endif
    printf("识别：优先 CIRCLE，失败再尝试 RECT（圆检测参数完全沿用上一版）\n");
    printf("终端输入 start 回车：触发一次识别并返回 形状+中心坐标\n");
    printf("窗口按 q / ESC：退出\n");

    int fl = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, fl | O_NONBLOCK);

    void *handle = NULL;
    MV_CC_DEVICE_INFO_LIST stDeviceList;
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

    int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
    if (nRet != MV_OK || stDeviceList.nDeviceNum == 0) {
        printf("No camera found.\n");
        return -1;
    }

    nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[0]);
    if (nRet != MV_OK) {
        printf("CreateHandle failed.\n");
        return -1;
    }

    nRet = MV_CC_OpenDevice(handle);
    if (nRet != MV_OK) {
        printf("OpenDevice failed.\n");
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    MV_CC_SetEnumValue(handle, "TriggerMode", 0);

    nRet = MV_CC_StartGrabbing(handle);
    if (nRet != MV_OK) {
        printf("StartGrabbing failed.\n");
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    unsigned char *pData = (unsigned char *)malloc(40 * 1024 * 1024);
    if (!pData) {
        printf("malloc buffer failed.\n");
        MV_CC_StopGrabbing(handle);
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    cv::namedWindow("Check", cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback("Check", onMouse);

    bool detectActive = false;
    auto detectUntil = std::chrono::steady_clock::now();
    bool printedThisTrigger = false;

    while (true)
    {
        std::string line;
        while (pollCommandLine(line))
        {
            if (line == "start")
            {
                detectActive = true;
                printedThisTrigger = false;
                detectUntil = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
                printf("\n[CMD] start -> 开启一次识别（约1s）\n");
            }
            else if (line == "q" || line == "quit" || line == "exit")
            {
                printf("\n[CMD] exit\n");
                goto EXIT_LOOP;
            }
        }

        MV_FRAME_OUT_INFO_EX stInfo = {0};
        int ret = MV_CC_GetImageForBGR(handle, pData, 40 * 1024 * 1024, &stInfo, 1000);
        if (ret != MV_OK) continue;

        cv::Mat src(stInfo.nHeight, stInfo.nWidth, CV_8UC3, pData);
        cv::Mat show;
        cv::resize(src, show, cv::Size(WIN_W, WIN_H));

        if (detectActive)
        {
            cv::Vec3f circle;
            bool foundCircle = detectBestCircle(show, circle);

            if (foundCircle)
            {
                drawCircleOverlay(show, circle);

                if (!printedThisTrigger)
                {
                    printedThisTrigger = true;
                    printf("\n[DETECT] 形状: CIRCLE\n");
                    printf("中心像素 pu,pv: (%.1f, %.1f)  r=%.1f\n", circle[0], circle[1], circle[2]);
                    calcAndPrintMove((double)circle[0], (double)circle[1], "CIRCLE");
                }
            }
            else
            {
                std::vector<cv::Point> quad;
                cv::Point2f c;
                bool foundRect = detectBestRect(show, quad, c);

                if (foundRect)
                {
                    drawRectOverlay(show, quad, c);

                    if (!printedThisTrigger)
                    {
                        printedThisTrigger = true;
                        printf("\n[DETECT] 形状: RECT\n");
                        printf("中心像素 pu,pv: (%.1f, %.1f)\n", (double)c.x, (double)c.y);
                        calcAndPrintMove((double)c.x, (double)c.y, "RECT");
                    }
                }
                else
                {
                    std::vector<cv::Point> quadT;
                    cv::Point2f ct;
                    bool foundTrap = detectBestTrapezoid(show, quadT, ct);

                    if (foundTrap)
                    {
                        drawTrapezoidOverlay(show, quadT, ct);

                        if (!printedThisTrigger)
                        {
                            printedThisTrigger = true;
                            printf("\n[DETECT] 形状: TRAPEZOID\n");
                            printf("中心像素 pu,pv: (%.1f, %.1f)\n", (double)ct.x, (double)ct.y);
                            calcAndPrintMove((double)ct.x, (double)ct.y, "TRAPEZOID");
                        }
                    }
                }
}

            if (std::chrono::steady_clock::now() >= detectUntil)
            {
                detectActive = false;
                if (!printedThisTrigger)
                    printf("\n[DETECT] 识别结束：未检测到 CIRCLE/RECT/TRAPEZOID\n");
                printf("[DETECT] 返回正常模式（可继续点击取点/再次输入 start）\n");
            }
        }

        cv::drawMarker(show, cv::Point((int)WIN_CENTER_U, (int)WIN_CENTER_V),
                       cv::Scalar(255,255,0), cv::MARKER_CROSS, 20, 2);

        cv::imshow("Check", show);
        char key = (char)cv::waitKey(1);
        if (key == 'q' || key == 27) break;
    }

EXIT_LOOP:
    free(pData);
    MV_CC_StopGrabbing(handle);
    MV_CC_DestroyHandle(handle);
    return 0;
}

