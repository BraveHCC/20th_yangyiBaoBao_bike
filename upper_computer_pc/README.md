# 上位机 · 无人自行车感知与决策程序（Ubuntu PC）

本目录是无人自行车的**上位机（PC 端）**代码，跑在 Ubuntu x86_64 上，负责「看图 → 找路 → 出指令」，指令通过 UART 发给下位机 [TC377](../../lower_computer_tc377/)。

下位机只做平衡与执行，感知与决策全部在这里完成。

## 一、两个子目录

| 目录 | 性质 | 说明 |
| --- | --- | --- |
| [`program/`](program/) | **正式程序** | CMake 工程，可直接构建运行；摄像头取帧、预处理、巡线、锥桶/斑马线/转向牌识别、状态机决策、串口下发全在这里 |
| [`img_deal_test/`](img_deal_test/) | **测试代码** | 在本地电脑上做图像处理算法验证用的单文件程序（原始算法原型），不参与正式工程构建 |

## 二、数据流

```
UvcCamera::grab()                 # V4L2 + MJPG，640×480；或读视频文件
   └─ deal_apply()                # 11 步预处理流水线
        拉伸 → 低通 → 双边 → 蓝锥 HSV → 透视(鸟瞰) → 灰度
        → 自适应阈值 → Canny → 膨胀 → 闭运算 → 梯形 ROI 裁剪
        输出 edges_roi_：单通道二值图，锥桶像素被写成灰度 120
   │
CarObject::Update()               # 存进 bufferOrigin
   │
CarController::MakeChoice()       # 六阶段状态机
   START_STOP → WALK → THROUGH_DECELERATION_STRIP
   → STOP_ON_ZEBRA_CROSSING → CHANGE_WAY → THROUGH_STOP_STRIP
   │
ScreenCarPlanner::Navigate(mode)  # 中线 / 左单线 / 右单线 拟合 → 转角
   │
CarObject::SendCmdVel()           # 转向跳变限幅
   │
SerialPort::send_command()        # "1023A:%03d L:%1.1f1204\n" → 下位机
```

同一帧还会被 `DEBUG_PUBLISH_IMAGE` 推到 8080 端口的网页调试面板（仅 `DEBUG` 版），可以在浏览器里看实时图、叠加图元、在线改变量。

## 三、依赖

- Ubuntu 20.04+ / g++（C++17）/ CMake ≥ 3.16
- OpenCV 4（`find_package(OpenCV REQUIRED)`）
- OpenNI2：仓库内 `program/OpenNI2/` 已带 `Include/` 头文件与 `libs/` 运行库（`libOpenNI2.so` + `Drivers/`），只在 `RECIEVE_REAL_CAMERA` 打开时才真正用到
- 串口用 Linux `termios` API，因此**只能在 Linux 下编译**（`serial_port.cpp` 依赖 `<fcntl.h>` / `<unistd.h>`）

## 四、构建与运行

```bash
cd program
./build.sh            # Debug：cmake -B mybuild/debug -DDEBUG=ON  → mybuild/debug/program_debug
./build_release.sh    # Release：mybuild/release/program_release
./build_test.sh       # 测试目标：mybuild/program_test_*（走 main_test.cpp + IPM）

cd bin
../mybuild/debug/program_debug     # 必须从 bin/ 启动
```

**必须从 `program/bin/` 启动**：`my_car_config.yaml`、`vedio/` 等都用相对路径读取，换目录会读不到配置。

## 五、与下位机的接口

| 项 | 值 |
| --- | --- |
| 设备 | `/dev/ttyACM0`（打不开自动回退 `/dev/ttyUSB0`，反向亦可） |
| 参数 | 115200、8 数据位、无校验、1 停止位、原始模式、非阻塞 |
| 帧格式 | `1023A:%03d L:%1.1f1204\n`（`%03d` 舵机角，`%1.1f` 速度） |
| 下位机侧 | `code/Communication/communication.c::Telecontrol()`：角度 × 0.2（限幅 ±20）、速度 × (-0.04) |

因为角度是 3 位定点、速度只有 1 位小数，`|角度| > 999` 或 `|速度| ≥ 10` 会把帧撑破，实际使用中要靠 `planner_config.yaml` 的 `commonSpeed` / `navigateMaxTurnStep` 控制在上限内。

## 六、默认状态与已知边界

- 不开 `RECIEVE_REAL_CAMERA` 时用 `VideoFileCamera` 读 `bin/vedio/xvxian/edges_output2.mp4` 循环播放（无摄像头也能调算法）；开宏才切到 UVC 相机 + 深度相机
- 不开 `PUBLISH_REAL_CMD` 时只算指令、不发串口（纯算法调试）
- 指令**只发不收**，下位机没有回传校验，联调时要注意失帧后车身保持上一帧角度
- `IPM.cpp` 只在 `-DTEST=ON` 的目标里编译，正式程序用的是 `uvc_camera.cpp` 里写死的四点透视矩阵
- 具体逐文件说明、配置项含义与踩坑清单见 [`program/README.md`](program/README.md)
