# 末端相机与吸盘抓取部署说明

## 1. 这次新增了什么

- `vision_detect.h/.cpp`：海康 MVS 相机取图 + OpenCV 识别圆、矩形、梯形，并用 `vision_calib.txt` 的单应性矩阵把像素中心换算为目标 TCP XY。
- `web_control.cpp`：新增 `/vision/detect`、`/vision/center`、`/vision/pick`，全部在原运动规划线程中串行执行，复用已有 MoveJ/MoveL 安全检查。完整抓放时端速度上限为 30；吸盘吸合保持 `0x04`，释放用 `0x08` 脉冲。
- 网页新增“末端相机与吸盘抓取”卡片，可设置形状、速度、下探深度和放置示教点。
- `calibrate_vision.py`：用对应点 CSV 拟合单应性并生成 `vision_calib.txt`。

没有编译相机依赖时程序仍可运行：真实模式下识别按钮会提示未编译，机械臂其他功能不受影响；演示模式自动使用假检测数据。

## 2. 工控机依赖检查（先执行，只看输出不要直接跑旧程序）

```bash
ls /opt/MVS/include/MvCameraControl.h
ls /opt/MVS/lib/64/libMvCameraControl.so
pkg-config --modversion opencv4
python3 -c "import numpy,cv2; print(cv2.__version__)"
lsusb
```

预期：前两条能列出文件，OpenCV 版本能正常打印。用 `lsusb` 或相机厂工具确认末端相机确实被工控机识别。若没有 MVS/OpenCV 开发文件，只能先用不带相机宏的版本验证机械臂和网页，不要把识别按钮当成可用。

## 3. 编译

在项目根目录执行。演示/无相机依赖版本：

```bash
g++ -std=c++11 -O2 -pthread -I. web_control.cpp vision_detect.cpp general_6s_new.cpp axis.cpp roscomm.cpp \
  -o web_robot.out -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1
```

真机相机版本：

```bash
g++ -std=c++11 -O2 -pthread -DHAVE_VISION=1 -I. -I/opt/MVS/include web_control.cpp vision_detect.cpp \
  general_6s_new.cpp axis.cpp roscomm.cpp -o web_robot.out \
  -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1 \
  -L/opt/MVS/lib/64 -Wl,-rpath,/opt/MVS/lib/64 -lMvCameraControl \
  $(pkg-config --cflags --libs opencv4)
```

`roscomm.cpp` 沿用现有网页后端编译方式；不要把 `final_good_zhb/build/run_robot` 拷过来运行，它的零点和标定属于旧机。

## 4. 启动与网页首次检查

安全前提：机械臂在蜡烛位或已知空位，周围无障碍物，急停在手边，示教器有人看着。先不要把物料放在吸盘正下方。

```bash
cd ~/桌面/shiyan3
cp vision_calib.example.txt vision_calib.txt
sudo ./web_robot.out
```

浏览器打开 `http://localhost:8080/` 后强刷一次（Ctrl+F5）。看“末端相机与吸盘抓取”卡片：未标定时应提示未标定；演示模式会显示假识别结果。

## 5. 标定采集（必须在当前机器重新做）

不要使用旧代码中的单应性矩阵、拍照 TCP、分拣关节角或 65mm 下探量。

1. 将机器人移到一个固定拍照悬停位，并保持该姿态不变；记录网页状态中的 TCP XYZ，写入标定工具的 `--capture-x/y/z`。
2. 在桌面同一平面放至少 6 个已知基坐标 XY 的标记点（不要共线）。在固定拍照位用旧候选工具 `final_good_zhb/src/camera_check.cpp` 单独编译出的相机工具点击标记中心，记录像素 `(pu,pv)`；该工具只取图和打印像素，不要让它控制机械臂。
3. 每个标记点对应的“目标 TCP XY”应填写为吸盘中心对准该标记时 TCP 应到的 XY。标记世界XY已知时，先用一个参考标记实测吸盘中心相对 TCP 的平面偏移，再统一换算；不要直接把旧 `TOOL_OFFSET` 抄进来。
4. 把对应点写成 CSV：

```csv
pu,pv,x,y
402.1,298.4,0.1200,-0.2000
...
```

5. 在工控机生成标定文件：

```bash
python3 calibrate_vision.py points.csv --capture-x <拍照位X> --capture-y <拍照位Y> --capture-z <拍照位Z>
cp vision_calib.txt ~/桌面/shiyan3/vision_calib.txt
```

6. 重启后端。网页状态应显示“标定已启用”，再用已知点复测：误差优先控制在 2~3mm 内。误差过大先查矩阵正负方向、拍照位姿是否变化和 CSV 单位（米，不是毫米）。

`calibrate_vision.py` 只做数学拟合，不会亲自判断你记录的标记世界坐标是否正确；记录错一个点，后面的自动对中都会错。

## 6. 上机调试顺序（重要）

1. 不放物料：点“回到机械零位”、关节小 Jog，确认网页与示教器一致。
2. 相机只取图/识别：把圆、矩形、梯形分别放在取景范围内点“仅识别”；确认形状和像素中心稳定。
3. 只做 XY 对中：点“识别并XY对中”，确认吸盘停在物料中心上方；偏差大就停下重标定，不要下探。
4. 示教放置点：把机器人移到放置悬停位（放在目标上方、已抬升），在“示教与回放”中记录，名字如 `place_circle`；分别记录三类物料的放置点。
5. 空载下探验证：没有物料时用很小的下探量试一次（例如先 5mm），确认方向是向下且不会撞桌面。
6. 吸盘抓取：放一个轻物料，下探量调到吸盘刚接触表面；点“视觉抓取并放置”，选择对应放置点。观察终端日志每一步，异常立即停止并按急停。
7. 连续重复 5 次；若滑落、吸不住或放偏，先查下探深度、真空等待（代码吸合后等 3 秒）、标定误差，不要先加速度。

## 7. 常见问题

- **相机未就绪**：先查第 2 节的 MVS 路径和 `ldd web_robot.out`；本机没有相机时普通编译版本来就会提示未编译相机支持。
- **能识别像素但不能对中**：说明 `vision_calib.txt` 不存在、`valid=0` 或矩阵无效；不要改成 1，必须先拟合。
- **对中反方向**：多半是标定点记录的 X/Y 写反或相机安装方向变化；回到第 5 节复测已知点，不要在网页上改符号硬凑。
- **下探撞物料/桌面**：下探深度按“当前悬停高度到接触面”的距离填写，并留 0~2mm 压缩量；真空吸盘不能靠撞击密封。
- **放下后吸不住/带不起**：检查伺服是否已上电（输出级才有 24V）、吸盘是否密封、物料表面是否平整，再延长吸合等待；当前代码吸合等待 3 秒。
- **网页仍显示旧界面**：三个文件要一起覆盖，重新编译并重启后端；浏览器 Ctrl+F5 强刷。服务端已加禁缓存头，但旧标签页仍需刷新。

## 8. 当前验证边界

本轮已在 PC 演示模式完成编译、接口冒烟、视觉假检测、XY 对中与抓放动画链路验证。以下仍未在工控机/真机验证：MVS 驱动枚举、真实相机取图、当前机器单应性标定、吸盘真空建立、下探深度、放置点落点和夹爪路径。第一版只开放吸盘，不开放夹爪自动抓取。
