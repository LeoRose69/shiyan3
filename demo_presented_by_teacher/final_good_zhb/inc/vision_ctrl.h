#ifndef VISION_CTRL_H
#define VISION_CTRL_H

// --- 實測標定數據 ---
#define CAM_K_XV  -0.000177   // 機器人X對應圖像V
#define CAM_K_YU   0.000197   // 機器人Y對應圖像U

#define TOOL_OFFSET_X  -0.1250 // (吸盤X - 相機X)
#define TOOL_OFFSET_Y   0.0440 // (吸盤Y - 相機Y)

#define IMG_CENTER_U  413.0   // 相機中心 U
#define IMG_CENTER_V  297.0   // 相機中心 V

// 外部調用接口
bool Vision_Process_OneShot(double &x_rel, double &y_rel);

#endif
