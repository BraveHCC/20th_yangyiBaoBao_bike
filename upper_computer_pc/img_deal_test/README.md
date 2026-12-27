# img_deal_test · 本地图像处理测试代码

> **本文件夹是在本地电脑（Ubuntu PC）上进行图像处理算法测试的代码文件，不是车上最终运行的程序。**

原名为 `shanda_code_12_18`，内容是无人自行车视觉方案成型前的**单文件原型**：所有逻辑写在一个 `main.cpp` 里（`Bike` 类），一个文件就能 `g++` 编译跑起来，方便在 PC 上逐帧调透视矩阵和阈值。算法验证通过后再拆分成 `../program/` 里的工程化结构（相机类 / 规划器 / 控制器 / 状态机分层）。

## 一、文件说明

| 文件 | 行数 | 功能 |
| --- | --- | --- |
| `main.cpp` | 1595 | **主测试程序**（当前较新版本）。`Bike` 类把整条链路塞在一起：`get_warp_M()` 取透视矩阵 → `img_preprocess(bool show_steps)` 预处理（可逐步显示中间图）→ `img_HoughLines()` / `img_HoughLines_filter()` 霍夫直线 → `img_dynamic_center_task()` 动态中线 → `chuangkou()` 滑窗搜索 → `solve_linear_equations()` / `distance_to_line()` 线拟合与距离 → `zhuitong_test()` 锥桶测试 → `find_zebra_crossing()` 斑马线 → `keep_blue_and_white()` / `detect_blue_rectangle()` 转向蓝牌 → `state_change()` / `xunji()` 简易状态机与巡线 → `send_start_command()` / `send_stop_command()` 串口起停 |
| `main_source.cpp` | 1614 | 上面 `main.cpp` 的**未裁剪源版本**：`img_preprocess()` 不带 `show_steps` 参数，其余结构一致。可视为 `main.cpp` 的上一版，留作对照 |
| `main_pre.cpp` | 406 | **预处理单独测试**：只跑 `pre_deal/preprocess.h` 里的 `ImagePreprocessor`，把一张图依次做透视变换、低通、线性拉伸、二值化并逐张显示，用来标定透视矩阵与滤波参数 |
| `pre_deal/preprocess.cpp`、`pre_deal/preprocess.h` | 258 / 94 | 预处理组件：`ImagePreprocessor` 封装透视矩阵（含默认标定值及其逆矩阵）、`preprocess()`、低通 `applyLowpassFilter()`、线性拉伸 `applyLinearStretch*()` 系列；`ZebraDetector` 提供斑马线检测的状态机 `update()` / `reset()` |

## 二、编译与运行

无 CMake，直接单文件编译（需 OpenCV 4）：

```bash
# 主测试程序
g++ -std=c++17 -O2 main.cpp -o img_test $(pkg-config --cflags --libs opencv4)

# 预处理单测（需要 pre_deal/）
g++ -std=c++17 -O2 main_pre.cpp pre_deal/preprocess.cpp -o pre_test $(pkg-config --cflags --libs opencv4)

./img_test      # 需要图形界面，会大量 imshow 中间结果
```

程序里的视频/图片路径是**写死的本地绝对路径**（作者本机），换机器运行前要先改文件开头的路径常量。

## 三、与 `../program/` 的对应关系

| 原型里的实现 | 工程化后的位置 |
| --- | --- |
| `Bike::img_preprocess()` 大函数 | `program/code/uvc_camera.cpp::deal_apply()` + 各 `stepN_*()` |
| `img_dynamic_center_task()` / `chuangkou()` / Hough 系列 | `program/code/screen_car_planner.cpp`（`Line` 拟合 + `SearchLine()` + `Navigate()`） |
| `zhuitong_test()` | `UvcCamera::detectBlueConeMaskOnOblique()` + `ScreenCarPlanner::CheckBlueCone()` |
| `find_zebra_crossing()` | `UvcCamera::detectZebraByRises()` |
| `keep_blue_and_white()` / `detect_blue_rectangle()` | `UvcCamera::detectTurnSignByVote()` |
| `state_change()` / `xunji()` | `program/code/car_controller.cpp` 的六阶段状态机 |
| `send_start_command()` / `send_stop_command()` | `program/code/serial_port.cpp` |

## 四、注意

- 这是**算法原型留档**，路径、阈值、ROI 都带本机调试痕迹，不能直接搬到车上跑。
- 三个 `main*` 文件各自带 `main()`，互相冲突，**一次只能编译一个**。
- 编码为 UTF-8（含中文注释），与原下位机工程的 GBK 不同，别混着批量转码。
