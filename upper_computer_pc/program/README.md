# program · 上位机正式工程

无人自行车上位机主程序：OpenCV 视觉 + 巡线规划 + 比赛状态机 + 串口下发。CMake 工程，构建产物输出到 `bin/`。

```
program/
├── CMakeLists.txt              # 构建入口：TEST / DEBUG 两个开关
├── toolchain_ubuntu.cmake      # 固定用 /usr/bin/gcc、g++
├── build.sh / build_release.sh / build_test.sh
├── code/                       # 15 个 .cpp（12 个编入正式程序）
├── include/                    # 头文件（car_robot/ 业务头 + json/ + stb_image_write.h）
├── bin/                        # 配置、资源与可执行产物（运行时工作目录）
└── OpenNI2/                    # Include/ 头文件 + libs/ 运行库（可选深度相机）
```

## 一、文件功能（`code/`）

### 编入正式程序 `program_*`（12 个）

| 文件 | 行数 | 功能 |
| --- | --- | --- |
| `main.cpp` | 122 | 程序入口：`DEBUG` 下初始化调试管理器并起 8080 网页服务 → `CarObject.Run()` → 退出时关服务 |
| `car_object.cpp` | 268 | 整车对象：构造串口 / 控制器 / 规划器；`Init()` 读 `my_car_config.yaml`；`Run()` 按周期 T 跑「取帧 → 决策 → 下发」；`SendCmdVel()` 做转向跳变限幅；`Abort()` 退出 |
| `car_controller.cpp` | 368 | 六阶段比赛状态机（`START_STOP` 32 s → `WALK` → 减速带 → 斑马线停车 + 转向投票 → 换道 → 停止带结束并 `Abort`）；`CheckZebraCRossing()` 调斑马线检测；`Getturn()` 调转向牌投票；`AsynBiZhang()` 按 `turn_sequence.txt` 定时打角（当前调用已注释） |
| `screen_car_planner.cpp` | 839 | 巡线核心：最小二乘拟合车道线（`Line` / `LineFunction`）、`SearchLine()` 逐层左右搜索、`Navigate()` 三种模式（中线 / 左单线 / 右单线，单线用 `singleLineOffset` 造虚拟中线）、`clampTurn()` 限幅、`CheckBlueCone()` 统计灰度 120 像素判锥桶左右并锁存 |
| `uvc_camera.cpp` | 1462 | 感知主模块：V4L2 + MJPG 打开相机（或视频文件），`deal_apply()` 11 步预处理流水线出鸟瞰边缘图；`detectZebraByRises()` 斑马线、`detectTurnSignByVote()` 蓝牌转向投票、`detectBlueConeMaskOnOblique()` 蓝锥掩膜、`linearStretch*()` 2%~98% 拉伸 |
| `videofile_camera.cpp` | 153 | 用视频文件当相机：读到结尾自动回卷循环，便于无硬件调算法 |
| `DepthCameraOpenNI.cpp` | 115 | OpenNI2 深度相机：取 16UC1 深度（mm），按 5 m 归一化后上 JET 伪彩 |
| `car_camera_manager.cpp` | 14 | 占位：`CameraBufferManager::GenerateTestFrame()` 固定返回 `image.png` |
| `serial_port.cpp` | 120 | 串口通信：`/dev/ttyACM0` ↔ `/dev/ttyUSB0` 自动回退、115200 8N1 原始非阻塞、按 `1023A:%03d L:%1.1f1204\n` 封帧 |
| `yam_reader.cpp` | 145 | 自写极简 YAML 解析（单层 `key: value`，带类型转换），供三个配置文件使用 |
| `jsoncpp.cpp` | 158 KB | 第三方 jsoncpp，实现 `include/json/`，给调试面板收发 JSON |
| `debug_visualization.cpp` | 1081 | 自研网页调试面板：raw socket 实现 HTTP 服务（8080），支持推图、叠加点/线、在线改变量、事件日志 |

### 编入测试目标 `-DTEST=ON`（2 个）

| 文件 | 行数 | 功能 |
| --- | --- | --- |
| `main_test.cpp` | 89 | 测试入口：对 240×240 图像做透视变换，用视频文件跑通「取帧 → 透视 → 出图」，无 `DISPLAY` 时跳过窗口 |
| `IPM.cpp` | 244 | 逆透视映射：由 yaw/pitch/roll + 相机高度 + 内参算 `H_g2i` / `H_i2g`；`apply()` 固定 ROI 版、`applyFull()` 自动算地面 ROI 版、`getH_img2bev()` 供复用。**注意：不在正式目标里** |

### 未编入构建（2 个）

| 文件 | 行数 | 说明 |
| --- | --- | --- |
| `serial_demo.cpp` | 40 | 串口自测小程序（自带 `main`）：连发 5 帧角度 0/10/20/30/40、速度 1.5，验证串口链路 |
| `main_test.cpp` 之外的 `main.cpp` | — | 正式入口，见上表 |

## 二、头文件（`include/`）

| 文件 | 作用 |
| --- | --- |
| `car_robot/car_object.h` | `CarObject` 声明（帧缓冲、相机、控制器、规划器、串口、`bufferOrigin` / `depthBufferOrigin`） |
| `car_robot/controller_interface.h`、`route_planner_interface.h` | 控制器 / 规划器抽象接口（`IController`、`IRoutePlanner`） |
| `car_robot/derived/car_controller.h` | `CarController` 声明与 `Stage` 枚举 |
| `car_robot/derived/screen_car_planner.h` | `ScreenCarPlanner` 声明、`WALK_*` 模式常量与可调参数 |
| `car_robot/data_type.h` | `CmdVel`（舵机角 + 速度）等基础类型 |
| `car_robot/IPM.h` | `IPMParams` 与 `IPM` 类 |
| `car_robot/uvc_camera.h` | `UvcCamera` 声明（`TurnDir`、`TurnParams`、各 step 函数） |
| `car_robot/car_camera_manager.h` | `CameraBufferManager` 声明（占位） |
| `car_robot/yaml_reader.h` | `SimpleYAML` / `YAMLValue` 声明 |
| `car_robot/my_log.h` | 日志宏 `LOG_INFO` / `LOG_ERROR` |
| `icamera.h`、`uvc_camera.h`、`videofile_camera.h`、`DepthCameraOpenNI.h` | 相机族接口与实现声明 |
| `debug_visualization.h` | 调试面板 API 与 `DEBUG_*` 宏（`DEBUG_PUBLISH_IMAGE`、`DEBUG_DRAW_POINT`、`DEBUG_BIND_VARIABLE_INT` 等） |
| `myalgorithm.h` | 通用算法工具（白色像素判定 `IsWhite3`、压缩、透视变换等） |
| `config.h` | 编译期开关：`RECIEVE_REAL_CAMERA`、`PUBLISH_REAL_CMD` |
| `json/json.h`、`json/json-forwards.h` | jsoncpp 头文件 |
| `stb_image_write.h` | 第三方写图库（调试面板存图用） |

## 三、运行配置（`bin/`）

| 文件 | 内容 |
| --- | --- |
| `my_car_config.yaml` | 主配置：`controllerConfigFilePath`、`plannerConfigFilePath`、`image`、`T: 33`（主循环周期 ms）、`maxTurnStep: 23`（相邻指令最大转向跳变）、`videoPath` |
| `controller_config.yaml` | 状态机参数：`startState`、锥桶距离/比例/宽度、转向牌 ROI 四边界 |
| `planner_config.yaml` | 规划器参数：搜索层数 `maxSearch`/`maxLayerSearch`、拟合长度 `gujiLength`、三档速度 `speedBetweenLines`/`speedLeftLine`/`speedRightLine`、`xOffsetToAngel`（横向偏差→转角系数）、锥桶扫描框四点、`singleLineOffset: 45`（虚拟中线偏移）、`coneAvoidanceKeepTime`、`navigateMaxTurnStep` |
| `turn_sequence.txt` | 固定打角序列，每行「速度 转向 持续 ms」，首行为注释、读取时跳过 |
| `IPM_params.txt` | 逆透视标定参数（测试目标使用） |
| `debug_visualization_ui.html` | 8080 面板前端页面 |
| `image.png` | 无相机时的占位测试帧 |
| `program` / `program_debug` / `program_release` | 编译产物（`.gitignore` 已排除，不出现在仓库中） |

## 四、构建开关

| 选项 | 作用 |
| --- | --- |
| `-DTEST=ON` | 编 `main_test.cpp` 目标（含 `IPM.cpp`），用于单独调透视 |
| `-DDEBUG=ON` | 编 `program_debug`：定义 `DEBUG` 宏，开 8080 网页调试面板与叠加绘制；否则为 `program_release` |

两者都是 `-O0 -g`：调试优先，比赛现场直接跑带调试信息的版本。

## 五、注意事项

1. **必须在 `bin/` 下运行**：配置、视频、`turn_sequence.txt` 全是相对路径。
2. **两套透视并存**：正式程序用 `uvc_camera.cpp::initPerspectiveMatrix()` 里写死的四点 `{10,0}{630,0}{455,480}{190,480}`；`IPM.cpp` 只在测试目标中。要换成标定参数需把 `IPM.cpp` 加进 `PROGRAM_SRC`。
3. **锥桶判据是灰度 120**：`uvc_camera` 把锥桶像素写成 120，`screen_car_planner` 用 `119 < val < 121` 统计，两处必须同步改。
4. **串口只写不读**，无回传校验；帧宽受 `%03d` / `%1.1f` 限制。
5. **`uvc_camera.cpp` 前 800 多行是注释掉的历史实现**，实际生效代码从 `UvcCamera::preprocessForTurnLocalLike()` 开始，读代码时可跳过。
