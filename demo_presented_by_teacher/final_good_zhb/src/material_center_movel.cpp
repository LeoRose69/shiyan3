// ======================= Integrated Version =======================
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <iostream>
#include "MvCameraControl.h"
#include <opencv2/opencv.hpp>

using namespace std;
using namespace cv;

// =======================================================
//  固定 800x600 显示 + 相对MOVEL输出（dx,dy）
//  原逻辑：鼠标点击输出点的像素坐标与MOVEL(dx,dy)
//  新增：自动识别“视野中央附近”的圆形/长方形物料中心点，输出MOVEL(dx,dy)
// =======================================================

#define WIN_CENTER_U  400.0
#define WIN_CENTER_V  300.0

// 固定拍照位姿下的 TCP 世界坐标（你给的）
#define CAPTURE_TCP_X  (-0.0375)
#define CAPTURE_TCP_Y  (-0.4555)
#define CAPTURE_TCP_Z  ( 0.3094)

// 选择模型：1=Homography（推荐更准）；0=仿射（更简单）
#define USE_HOMOGRAPHY 1

// -------------------- 仿射模型（直接输出相对位移 dx/dy） --------------------
#define AFF_A_XU   ( 2.75751055e-07)   // du -> dx
#define AFF_B_XV   ( 1.80796041e-04)   // dv -> dx
#define AFF_C_YU   (-1.95638425e-04)   // du -> dy
#define AFF_D_YV   ( 1.32253667e-06)   // dv -> dy
#define AFF_OFF_X  (-0.123765719)      // center offset -> dx
#define AFF_OFF_Y  ( 0.045974768)      // center offset -> dy

// -------------------- Homography（像素->世界绝对X/Y） --------------------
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

// =======================================================
//  统一的输出函数：保持你的坐标算法不变，只更换“输入像素点来源”
// =======================================================
static inline void calcAndPrintMove(double pu, double pv, const char* tag)
{
    double du = pu - WIN_CENTER_U;
    double dv = pv - WIN_CENTER_V;

    double dx = 0.0, dy = 0.0;

#if USE_HOMOGRAPHY
    double x_tar = 0.0, y_tar = 0.0;
    pixelToWorldByH(pu, pv, x_tar, y_tar);

    // 输出相对位移（相对固定拍照TCP）
    dx = x_tar - CAPTURE_TCP_X;
    dy = y_tar - CAPTURE_TCP_Y;

    printf("\n========== Homography 相对MOVEL (%s) =========="
           "\n像素坐标 pu,pv : (%.1f, %.1f)"
           "\n目标世界 X,Y   : (%.5f, %.5f)"
           "\n初始世界 X,Y   : (%.5f, %.5f)"
           "\n相对位移 dx,dy : (%.5f, %.5f)"
           "\n>>> 建议指令: MOVEL %.5f %.5f 0"
           "\n=============================================\n",
           tag, pu, pv,
           x_tar, y_tar,
           (double)CAPTURE_TCP_X, (double)CAPTURE_TCP_Y,
           dx, dy,
           dx, dy);
#else
    // 仿射：直接输出相对位移
    dx = AFF_A_XU * du + AFF_B_XV * dv + AFF_OFF_X;
    dy = AFF_C_YU * du + AFF_D_YV * dv + AFF_OFF_Y;

    printf("\n========== 仿射 相对MOVEL (%s) =========="
           "\n像素坐标 pu,pv : (%.1f, %.1f)"
           "\n像素偏差 du,dv : (%.1f, %.1f)"
           "\n相对位移 dx,dy : (%.5f, %.5f)"
           "\n>>> 建议指令: MOVEL %.5f %.5f 0"
           "\n========================================\n",
           tag, pu, pv,
           du, dv,
           dx, dy,
           dx, dy);
#endif
}

// =======================================================
//  鼠标回调：保留原点击输出能力（算法不变）
// =======================================================
void onMouse(int event, int x, int y, int flags, void *userdata)
{
    if (event != EVENT_LBUTTONDOWN) return;
    (void)flags; (void)userdata;

    calcAndPrintMove((double)x, (double)y, "Mouse");
}

// =======================================================
//  自动识别：检测圆形/矩形物料中心点
//  思路：Canny + 闭运算 + 轮廓 -> 选取“面积足够大且离画面中心最近”的轮廓
//        4边形 => RECT；圆度高 => CIRCLE；否则 OTHER
// =======================================================
static bool detectMaterialCenter(const Mat& bgr800x600, Point2f& center, string& shapeName)
{
    if (bgr800x600.empty()) return false;

    Mat gray, blurImg, edges, binImg;
    cvtColor(bgr800x600, gray, COLOR_BGR2GRAY);
    GaussianBlur(gray, blurImg, Size(7,7), 0);

    // 边缘检测（对光照更鲁棒）
    Canny(blurImg, edges, 60, 180);

    // 闭运算连接边缘
    Mat kernel = getStructuringElement(MORPH_RECT, Size(5,5));
    morphologyEx(edges, binImg, MORPH_CLOSE, kernel, Point(-1,-1), 2);

    vector<vector<Point>> contours;
    findContours(binImg, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return false;

    const Point2f imgCenter((float)WIN_CENTER_U, (float)WIN_CENTER_V);

    int bestIdx = -1;
    double bestScore = 1e100;

    for (int i = 0; i < (int)contours.size(); ++i)
    {
        double area = contourArea(contours[i]);
        if (area < 1500.0) continue; // 过滤小噪声：必要时可按物料大小调整

        Moments m = moments(contours[i]);
        if (fabs(m.m00) < 1e-6) continue;
        Point2f c((float)(m.m10/m.m00), (float)(m.m01/m.m00));

        double dist = norm(c - imgCenter);
        double score = dist + 2000.0 / max(area, 1.0); // 更偏向“离中心近”，同时惩罚小面积

        if (score < bestScore)
        {
            bestScore = score;
            bestIdx = i;
        }
    }

    if (bestIdx < 0) return false;

    vector<Point> cnt = contours[bestIdx];
    double peri = arcLength(cnt, true);

    vector<Point> approx;
    approxPolyDP(cnt, approx, 0.02 * peri, true);

    // 矩形（含旋转矩形）：用 minAreaRect 的中心更稳定
    if (approx.size() == 4)
    {
        RotatedRect rr = minAreaRect(cnt);
        center = rr.center;
        shapeName = "RECT";
        return true;
    }

    // 圆度判断
    double area = contourArea(cnt);
    double circularity = 0.0;
    if (peri > 1e-6) circularity = 4.0 * CV_PI * area / (peri * peri);

    Moments m = moments(cnt);
    if (fabs(m.m00) < 1e-6) return false;
    center = Point2f((float)(m.m10/m.m00), (float)(m.m01/m.m00));

    if (circularity > 0.78) shapeName = "CIRCLE";
    else shapeName = "OTHER";

    return true;
}

int main()
{
    printf("===== 800x600 标定运行模式（相对MOVEL）=====\n");
#if USE_HOMOGRAPHY
    printf("模型：Homography（推荐）\n");
#else
    printf("模型：Affine（4参数）\n");
#endif
    printf("固定拍照TCP: (%.4f, %.4f, %.4f)\n",
           (double)CAPTURE_TCP_X, (double)CAPTURE_TCP_Y, (double)CAPTURE_TCP_Z);

    printf("\n按键说明：\n");
    printf("  q  退出\n");
    printf("  a  自动识别开/关\n");
    printf("  p  以当前识别到的中心点打印一次 MOVEL(dx,dy)\n");
    printf("  鼠标左键  点击任意点打印 MOVEL(dx,dy)\n\n");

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
    MV_CC_StartGrabbing(handle);

    unsigned char *pData = (unsigned char *)malloc(40 * 1024 * 1024);
    if (!pData) {
        printf("malloc buffer failed.\n");
        MV_CC_StopGrabbing(handle);
        MV_CC_DestroyHandle(handle);
        return -1;
    }

    MV_FRAME_OUT_INFO_EX stInfo = {0};

    namedWindow("Check", WINDOW_AUTOSIZE);
    setMouseCallback("Check", onMouse, NULL);

    bool autoMode = true;
    bool printOnce = false;

    // 自动打印防抖：中心点稳定若干帧后只打印一次；物料移开/变化后复位
    Point2f lastC(-1.f, -1.f);
    int stableCount = 0;
    bool alreadyPrinted = false;

    while (1)
    {
        int ret = MV_CC_GetImageForBGR(handle, pData, 40 * 1024 * 1024, &stInfo, 1000);
        if (ret == MV_OK)
        {
            Mat src(stInfo.nHeight, stInfo.nWidth, CV_8UC3, pData);
            Mat show;

            // 标定/测试统一 800x600
            resize(src, show, Size(800, 600));

            // 画画面中心十字，便于你把物料放中间
            drawMarker(show,
                       Point((int)WIN_CENTER_U, (int)WIN_CENTER_V),
                       Scalar(255, 255, 0),
                       MARKER_CROSS, 22, 2);

            Point2f c;
            string shape;
            bool found = false;

            if (autoMode)
            {
                found = detectMaterialCenter(show, c, shape);
                if (found)
                {
                    // 画中心点
                    circle(show, c, 6, Scalar(0, 255, 0), 2);
                    drawMarker(show, c, Scalar(0, 255, 0), MARKER_CROSS, 22, 2);
                    putText(show, shape, Point((int)c.x + 10, (int)c.y - 10),
                            FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 255, 0), 2);

                    // 防抖：连续若干帧中心点变化小于阈值，认为稳定
                    if (lastC.x >= 0)
                    {
                        if (norm(c - lastC) < 2.0)
                            stableCount++;
                        else
                            stableCount = 0;
                    }
                    lastC = c;

                    // 触发策略：
                    // 1) 按 p：打印一次（不限制稳定帧）
                    if (printOnce)
                    {
                        calcAndPrintMove((double)c.x, (double)c.y, (string("Auto-") + shape).c_str());
                        printOnce = false;
                        alreadyPrinted = true;
                    }

                    // 2) 自动：稳定 N 帧后自动打印一次（符合“放在视野中央就输出”）
                    const int N_STABLE = 8;
                    if (!alreadyPrinted && stableCount >= N_STABLE)
                    {
                        calcAndPrintMove((double)c.x, (double)c.y, (string("AutoStable-") + shape).c_str());
                        alreadyPrinted = true;
                    }
                }
                else
                {
                    // 未检测到物料：复位状态
                    lastC = Point2f(-1.f, -1.f);
                    stableCount = 0;
                    alreadyPrinted = false;
                }
            }
            else
            {
                // 关闭自动模式时，复位
                lastC = Point2f(-1.f, -1.f);
                stableCount = 0;
                alreadyPrinted = false;
            }

            imshow("Check", show);

            char key = (char)waitKey(10);
            if (key == 'q') break;
            if (key == 'a') {
                autoMode = !autoMode;
                printf("[Info] Auto mode: %s\n", autoMode ? "ON" : "OFF");
            }
            if (key == 'p') {
                printOnce = true;
            }
        }
    }

    free(pData);
    MV_CC_StopGrabbing(handle);
    MV_CC_DestroyHandle(handle);
    return 0;
}
