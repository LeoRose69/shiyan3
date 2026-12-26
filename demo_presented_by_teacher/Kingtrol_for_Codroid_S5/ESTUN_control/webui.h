#ifndef WEB_UI_H_
#define WEB_UI_H_

#include "general_6s.h"

/**
 * @brief 启动内置 HTTP Web 示教控制界面服务（阻塞运行，也可放入独立线程）
 * @param port HTTP 监听端口，默认 8080
 * @return 0 正常退出，-1 启动失败
 */
int start_webui(int port = 8080);

#endif /* WEB_UI_H_ */
