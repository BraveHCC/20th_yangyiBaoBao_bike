// /*hcc 2025.11.25 测试   尝试把摄像头以UVC+opencv+MJPG方式打开
//  * UvcCamera 类的实现文件
//  * 使用 V4L2 接口打开 UVC 摄像头，设置 MJPG 编码以保证 30fps
//  */
// #include "uvc_camera.h"
// #include <iostream>
// #include <algorithm>
// #include <cmath>



// /* -----------------------------转向标志专用预处理（完全按本地流程）----------------------------- */
// /*
//  * 本地流程：median(3) -> warpPerspective -> HSV -> 只拉伸V(2%~98%) -> HSV2BGR
//  * 产物：birdview 下的 BGR（H尽量不动，利于蓝色阈值稳定）
//  */
// static void preprocess_for_turn_local_like(
//     const cv::Mat& raw_bgr,
//     const cv::Mat& perspective_matrix,
//     UvcCamera* self,                 // 为了复用 self->linearStretchPercentGrayU8
//     cv::Mat& warped1_stretched_out)
// {
//     warped1_stretched_out.release();
//     if (raw_bgr.empty() || raw_bgr.channels() != 3) return;

//     // 1) median
//     cv::Mat median_blur;
//     cv::medianBlur(raw_bgr, median_blur, 3);

//     // 2) warpPerspective（尺寸用原图尺寸，和本地一致）
//     cv::Mat warped_color;
//     cv::warpPerspective(median_blur, warped_color, perspective_matrix, raw_bgr.size());

//     // 3) HSV
//     cv::Mat hsv;
//     cv::cvtColor(warped_color, hsv, cv::COLOR_BGR2HSV);

//     std::vector<cv::Mat> ch;
//     cv::split(hsv, ch); // H,S,V

//     // 4) 只拉伸 V：2%~98% → 0..255（本地参数）
//     cv::Mat v_stretched;
//     self->linearStretchPercentGrayU8(ch[2], v_stretched, 2.0, 98.0, 0.0, 255.0);
//     ch[2] = v_stretched;

//     cv::merge(ch, hsv);

//     // 5) HSV → BGR
//     cv::cvtColor(hsv, warped1_stretched_out, cv::COLOR_HSV2BGR);
// }

// void UvcCamera::preprocessForTurnLocalLike(const cv::Mat& raw_bgr, cv::Mat& turn_bgr_out) {
//     turn_bgr_out.release();
//     if (raw_bgr.empty() || raw_bgr.channels() != 3) return;

//     // 1) median(3)
//     cv::Mat median_blur;
//     cv::medianBlur(raw_bgr, median_blur, 3);

//     // 2) warpPerspective（尺寸用原图尺寸）
//     cv::Mat warped_color;
//     cv::warpPerspective(median_blur, warped_color, getPerspectiveMatrix(), raw_bgr.size());

//     // 3) HSV
//     cv::Mat hsv;
//     cv::cvtColor(warped_color, hsv, cv::COLOR_BGR2HSV);

//     std::vector<cv::Mat> ch;
//     cv::split(hsv, ch); // H,S,V

//     // 4) 只拉伸 V：2%~98% -> 0..255（本地参数）
//     cv::Mat v_stretched;
//     linearStretchPercentGrayU8(ch[2], v_stretched, 2.0, 98.0, 0.0, 255.0);
//     ch[2] = v_stretched;

//     cv::merge(ch, hsv);

//     // 5) HSV -> BGR
//     cv::cvtColor(hsv, turn_bgr_out, cv::COLOR_HSV2BGR);
// }


// /* -----------------------------斑马线上升沿统计（仅认255）-------------------------------- */
// static inline int countRisesInRowRange_255Only(const uchar* row_ptr, int x0, int x1) {
//     int rises = 0;
//     int prev = (row_ptr[x0] == 255) ? 1 : 0;
//     for (int x = x0 + 1; x <= x1; ++x) {
//         int cur = (row_ptr[x] == 255) ? 1 : 0;  // 只认255，忽略120锥桶
//         if (prev == 0 && cur == 1) ++rises;
//         prev = cur;
//     }
//     return rises;
// }


// UvcCamera::UvcCamera(int index, int width, int height, int fps)
//     : camera_index_(index), width_(width), height_(height), fps_(fps) {
//     initPerspectiveMatrix();
// }

// // 文件路径构造：以视频文件作为数据源
// UvcCamera::UvcCamera(const std::string& video_path, int fps)
//     : camera_index_(0), width_(640), height_(480), fps_(fps), use_file_(true), video_path_(video_path) {
//     initPerspectiveMatrix();
// }

// UvcCamera::~UvcCamera() {
//     close();
// }

// bool UvcCamera::open() {
//     if (use_file_) {
//         cap_.open(video_path_);
//         if (!cap_.isOpened()) {
//             std::cerr << "[UvcCamera] 无法打开视频文件: " << video_path_ << "\n";
//             return false;
//         }
//         std::cout << "[UvcCamera] 文件模式开启, path=" << video_path_ << "\n";
//     } else {
//         cap_.open(camera_index_, cv::CAP_V4L2);
//         if (!cap_.isOpened()) {
//             std::cerr << "[UvcCamera] 无法打开 /dev/video" << camera_index_ << "\n";
//             return false;
//         }

//         cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
//         cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));
//         cap_.set(cv::CAP_PROP_FRAME_WIDTH,  width_);
//         cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
//         cap_.set(cv::CAP_PROP_FPS,          fps_);
//     }

//     for (int i = 0; i < 8; ++i) cap_.grab();

//     // ROI mask
//     buf_mask_ = cv::Mat::zeros(cv::Size(640, 480), CV_8U);
//     std::vector<cv::Point> pts{{10,0},{630,0},{455,480},{190,480}};
//     cv::fillPoly(buf_mask_, std::vector<std::vector<cv::Point>>{pts},
//                  cv::Scalar(255));

//     kernel_dilate_ = cv::Mat::ones(5, 5, CV_8U);
//     kernel_close_  = cv::getStructuringElement(cv::MORPH_RECT, {4,4});

//     return true;
// }


// bool UvcCamera::grab() {
//     if (!cap_.isOpened()) return false;

//     if (!cap_.grab()) return false;
//     if (!cap_.retrieve(frame_) || frame_.empty()) return false;

//     // 文件模式下统一尺寸到 640x480，以适配后续固定 ROI 与透视矩阵
//     if (use_file_) {
//         if (frame_.cols != 640 || frame_.rows != 480) {
//             cv::resize(frame_, frame_, cv::Size(640, 480));
//             static bool log_once = false;
//             if (!log_once) {
//                 std::cout << "[UvcCamera] 文件模式，原始尺寸="
//                           << frame_.cols << "x" << frame_.rows
//                           << ", 已缩放到 640x480\n";
//                 log_once = true;
//             }
//         }
//     }

//     edges_roi_.release();

//     if (frame_.cols == 640 && frame_.rows == 480 &&
//         !buf_mask_.empty()) {
//         deal_apply(frame_, edges_roi_);
//     } else {
//         static bool warn_once = false;
//         if (!warn_once) {
//             std::cerr << "[UvcCamera] 帧尺寸或 ROI mask 异常，跳过处理: size="
//                       << frame_.cols << "x" << frame_.rows
//                       << " mask_empty=" << buf_mask_.empty() << "\n";
//             warn_once = true;
//         }
//     }

//     return true;
// }


// const cv::Mat& UvcCamera::getFrame(int channel) const {
//     if (channel == 0) return frame_;
//     if (channel == 1) return edges_roi_;
//     return empty_;
// }


// void UvcCamera::close() {
//     if (cap_.isOpened()) cap_.release();
// }

// bool UvcCamera::isOpened() const {
//     return cap_.isOpened();
// }

// // =========================================================
// // 总入口：跑道/斑马线预处理（原逻辑不动）
// // =========================================================

// /**
//  * @brief 对单帧彩色图执行完整预处理流程（顺序固定）
//  * @param raw_bgr 输入：原始彩色图（BGR）
//  * @param edges_cropped 输出：ROI 内边缘结果（单通道）
//  */
// void UvcCamera::deal_apply(const cv::Mat& raw_bgr, cv::Mat& edges_cropped) {
//     if (raw_bgr.empty()) return;
//     if (raw_bgr.cols != 640 || raw_bgr.rows != 480) return;

//     if (buf_mask_.empty()) return;
//     if (kernel_dilate_.empty() || kernel_close_.empty()) return;


//     const cv::Size warp_size(raw_bgr.cols, raw_bgr.rows);

//     // Step1
//     step1_colorStretch(raw_bgr, buf_stretched_);

//     // Step2
//     step2_lowpass(buf_stretched_, buf_lowpass_);

//     // Step3
//     step3_bilateral(buf_lowpass_, buf_bilateral_);

//     // ===== [新增] 斜视图检测蓝色锥桶（在 buf_bilateral_ 上）=====12.15
//     detectBlueConeMaskOnOblique(buf_bilateral_, buf_cone_src_);

//     // ===== [新增] 锥桶 mask 做同样透视变换到鸟瞰（INTER_NEAREST 很关键）=====
//     cv::warpPerspective(buf_cone_src_, buf_cone_warp_, getPerspectiveMatrix(), warp_size,
//                         cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
//     // ================================================12.15

//     // Step4
//     step4_warpPerspective(buf_bilateral_, buf_warped_, warp_size);

//     // Step5
//     step5_toGray(buf_warped_, buf_gray_);

//     // Step6
//     int white_threshold = 255;
//     step6_adaptiveThreshold(buf_gray_, buf_thresholded_, white_threshold);

//     // Step7
//     step7_canny(buf_thresholded_, buf_edges_);

//     // Step8/9 就地处理
//     step8_dilate(buf_edges_);
//     step9_close(buf_edges_);

//     // Step10：mask 只需要创建一次（见下一条）
//     step11_cropByMask(buf_edges_, buf_mask_, edges_cropped);


//     // ===== [新增] 把锥桶写进 edges_cropped，以 120，优先级高于跑道（覆盖）=====12.15
//     // 只在 ROI 内写（保持与你输出一致）
//     if (!buf_cone_warp_.empty()) {
//         cv::Mat cone_roi;
//         cv::bitwise_and(buf_cone_warp_, buf_mask_, cone_roi);  // ROI 限制（0/255）
//         edges_cropped.setTo(120, cone_roi);                    // 覆盖 255 -> 120
//     }
// }


// // =========================
// // Step 函数实现（顺序不变）
// // =========================

// void UvcCamera::step1_colorStretch(const cv::Mat& input, cv::Mat& output) {
//     // 与原 main_pre 一致：20%~98% 百分位映射到 0~255
//     linearStretchColorPercent(input, output, 20.0, 98.0, 0.0, 255.0);
// }

// void UvcCamera::step2_lowpass(const cv::Mat& input, cv::Mat& output) {
//     // 与原 main_pre 一致：3x3 高斯 + sigma=1.0
//     cv::GaussianBlur(input, output, cv::Size(3, 3), 1.0, 0);
// }

// void UvcCamera::step3_bilateral(const cv::Mat& input, cv::Mat& output) {
//     // 与原 main_pre 一致：双边滤波参数 (5,75,75)
//     cv::bilateralFilter(input, output, 5, 75, 75);
// }

// void UvcCamera::step4_warpPerspective(const cv::Mat& input, cv::Mat& output, const cv::Size& size) {
//     // 使用固定透视矩阵
//     cv::warpPerspective(input, output, getPerspectiveMatrix(), size);
// }

// void UvcCamera::step5_toGray(const cv::Mat& input, cv::Mat& gray) {
//     cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
// }

// void UvcCamera::step6_adaptiveThreshold(const cv::Mat& gray, cv::Mat& binary, int& threshold) {
//     // 与原 main_pre 一致：从 255 开始，每次减 5，直到 sum(binary) > 1200000 或阈值到 0
//     threshold = 255;
//     while (true) {
//         cv::threshold(gray, binary, threshold, 255, cv::THRESH_BINARY);
//         double sum_val = cv::sum(binary)[0];
//         if (sum_val > 1200000.0) break;
//         threshold -= 5;
//         if (threshold < 0) {
//             threshold = 0;
//             break;
//         }
//     }
// }

// void UvcCamera::step7_canny(const cv::Mat& input, cv::Mat& edges) {
//     cv::Canny(input, edges, 0, 150);
// }

// void UvcCamera::step8_dilate(cv::Mat& edges) {
//     cv::dilate(edges, edges, kernel_dilate_, cv::Point(-1, -1), 2);
// }

// void UvcCamera::step9_close(cv::Mat& edges) {
//     cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel_close_);
// }

// void UvcCamera::step10_makeRoiMask(cv::Mat& mask, const cv::Size& size) {
//     // 注意：原始算法 ROI 点是按 640x480 写死的，这里保持点不变，但 mask 尺寸按当前图像 size
//     // 如果你的 size 不是 640x480，ROI 形状可能不符合预期（但不会因尺寸不匹配而崩）
//     mask = cv::Mat::zeros(size, CV_8U);
//     std::vector<cv::Point> pts{{10, 0}, {630, 0}, {455, 480}, {190, 480}};
//     std::vector<std::vector<cv::Point>> pts_vec{pts};
//     cv::fillPoly(mask, pts_vec, cv::Scalar(255));
// }

// void UvcCamera::step11_cropByMask(const cv::Mat& edges, const cv::Mat& mask, cv::Mat& edges_cropped) {
//     cv::bitwise_and(edges, edges, edges_cropped, mask);
// }

// // =========================================================
// // 内嵌替代 preprocess.* 的关键能力实现
// // =========================================================

// void UvcCamera::initPerspectiveMatrix() {
//     // 直接使用你 preprocess.cpp 的默认 3x3 透视矩阵
//     perspective_matrix_ = (cv::Mat_<double>(3, 3) <<
//         -0.9644909108034286, -2.750306112837905,  634.8686069511168,
//         -2.444878230572388e-16, -5.706885184138652, 1236.69680700763,
//          1.575672062473749e-18, -0.008571159461241413, 1.0);
// }

// void UvcCamera::linearStretchColorPercent(const cv::Mat& input_bgr, cv::Mat& output_bgr,
//                                          double lower_percent, double upper_percent,
//                                          double dst_min, double dst_max) {
//     CV_Assert(!input_bgr.empty());
//     CV_Assert(input_bgr.channels() == 3);

//     cv::Mat ch[3];
//     cv::split(input_bgr, ch);

//     for (int i = 0; i < 3; ++i) {
//         cv::Mat u8;
//         if (ch[i].type() != CV_8U) ch[i].convertTo(u8, CV_8U);
//         else u8 = ch[i];

//         cv::Mat stretched_u8;
//         linearStretchPercentGrayU8(u8, stretched_u8, lower_percent, upper_percent, dst_min, dst_max);
//         ch[i] = stretched_u8;
//     }

//     cv::merge(ch, 3, output_bgr);
// }

// void UvcCamera::linearStretchPercentGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
//                                           double lower_percent, double upper_percent,
//                                           double dst_min, double dst_max) {
//     CV_Assert(!input_u8.empty());
//     CV_Assert(input_u8.type() == CV_8U);
//     CV_Assert(input_u8.channels() == 1);

//     const int total = input_u8.rows * input_u8.cols;
//     int counts[256] = {0};

//     for (int r = 0; r < input_u8.rows; ++r) {
//         const uchar* row = input_u8.ptr<uchar>(r);
//         for (int c = 0; c < input_u8.cols; ++c) {
//             counts[row[c]]++;
//         }
//     }

//     int lower_target = static_cast<int>(std::round(lower_percent / 100.0 * total));
//     int upper_target = static_cast<int>(std::round(upper_percent / 100.0 * total));
//     lower_target = std::clamp(lower_target, 0, total - 1);
//     upper_target = std::clamp(upper_target, 0, total - 1);

//     int cumulative = 0;
//     int src_min = 0;
//     for (int i = 0; i < 256; ++i) {
//         cumulative += counts[i];
//         if (cumulative > lower_target) { src_min = i; break; }
//     }

//     cumulative = 0;
//     int src_max = 255;
//     for (int i = 0; i < 256; ++i) {
//         cumulative += counts[i];
//         if (cumulative > upper_target) { src_max = i; break; }
//     }

//     if (src_max == src_min) {
//         src_max = std::min(255, src_min + 1);
//     }

//     linearStretchGrayU8(input_u8, output_u8,
//                         static_cast<double>(src_min),
//                         static_cast<double>(src_max),
//                         dst_min, dst_max);
// }

// void UvcCamera::linearStretchGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
//                                     double src_min, double src_max,
//                                     double dst_min, double dst_max) {
//     CV_Assert(!input_u8.empty());
//     CV_Assert(input_u8.type() == CV_8U);
//     CV_Assert(input_u8.channels() == 1);
//     CV_Assert(src_max > src_min);
//     CV_Assert(dst_max > dst_min);

//     cv::Mat temp64;
//     input_u8.convertTo(temp64, CV_64F);

//     double scale = (dst_max - dst_min) / (src_max - src_min);
//     temp64 = (temp64 - src_min) * scale + dst_min;

//     cv::min(temp64, dst_max, temp64);
//     cv::max(temp64, dst_min, temp64);

//     temp64.convertTo(output_u8, CV_8U);
// }

// // bool UvcCamera::preprocess(cv::Mat& out) {
// //     if (!isOpened()) return false;
// //     if (frame_.empty()) return false;
// //     if (buf_mask_.empty()) return false;
// //     if (kernel_dilate_.empty() || kernel_close_.empty()) return false;

// //     deal_apply(frame_, out);
// //     return !out.empty();
// // }


// void UvcCamera::detectBlueConeMaskOnOblique(const cv::Mat& bgr, cv::Mat& cone_mask_u8) {
//     cone_mask_u8.release();
//     if (bgr.empty() || bgr.channels() != 3) return;

//     cv::Mat hsv;
//     cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

//     // 蓝色范围：需要你现场微调，但这是一个常用起点
//     // H: 100~130 常见蓝；S/V 下限避免灰、阴影
//     const cv::Scalar lower_blue(100, 80, 40);
//     const cv::Scalar upper_blue(130, 255, 255);

//     cv::inRange(hsv, lower_blue, upper_blue, cone_mask_u8); // 输出 0/255

//     // 形态学清理（不影响你 Step1~Step11 参数，只是锥桶支路用）
//     cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
//     cv::morphologyEx(cone_mask_u8, cone_mask_u8, cv::MORPH_OPEN,  k);
//     cv::morphologyEx(cone_mask_u8, cone_mask_u8, cv::MORPH_CLOSE, k);
// }



// // =========================================================
// // 斑马线检测（原逻辑不动）
// // =========================================================
// /**
//  * @brief 基于边缘图的斑马线检测（抽样扫描 + 连续帧确认 + 锁存）
//  *
//  * 检测思想说明：
//  * 1) 在鸟瞰视角的边缘图（edges_roi_）中，斑马线表现为多条竖向白色条纹
//  * 2) 对若干“水平扫描行”统计 0 -> 255 的跳变次数（上升沿）
//  * 3) 若单行中上升沿数量足够多，说明该行穿过了多条斑马线条纹
//  * 4) 单帧内：要求有足够多的扫描行满足条件，才认为该帧“可能存在斑马线”
//  * 5) 多帧内：要求连续若干帧都满足条件，才最终确认斑马线
//  * 6) 一旦确认后进入锁存状态，后续帧直接返回检测成功，不再扫描，节省算力
//  *
//  * 像素约定：
//  * - edges_roi_ 为 CV_8UC1 单通道图
//  * - 像素值含义：
//  *     255 : 跑道/斑马线边缘（有效边缘）
//  *     120 : 蓝色锥桶区域（人为写入，需在检测中忽略）
//  *       0 : 背景
//  *
//  * @param col_start          扫描区域左边界（列坐标）
//  * @param col_end            扫描区域右边界（列坐标）
//  * @param row_start          扫描区域上边界（行坐标）
//  * @param row_end            扫描区域下边界（行坐标）
//  * @param row_step           行抽样步长（>=1），如 3 表示每 3 行扫描 1 行
//  * @param rises_thresh       单行判据：上升沿数量 > rises_thresh 认为该行命中
//  * @param min_hit_rows       单帧判据：命中行数 >= min_hit_rows 才认为该帧有效
//  * @param consecutive_frames 多帧判据：连续多少帧有效才最终确认斑马线
//  * @param reset              是否重置检测器状态（true 时清空锁存与计数）
//  *
//  * @return int
//  *   1 : 已确认检测到斑马线（锁存后将一直返回 1，直到 reset）
//  *   0 : 当前未确认检测到斑马线
//  */
// int UvcCamera::detectZebraByRises(int col_start, int col_end,
//                                   int row_start, int row_end,
//                                   int row_step,
//                                   int rises_thresh,
//                                   int min_hit_rows,
//                                   int consecutive_frames,
//                                   bool reset) {
//     // -------------------- 重置检测器状态 --------------------
//     // reset 一般在程序启动、新一段流程或状态机切换时调用
//     if (reset) {
//         zebra_locked_ = false;      // 解除“已确认斑马线”的锁存状态
//         zebra_consec_hit_ = 0;      // 清零连续命中帧计数
//         return 0;
//     }

//     // -------------------- 已锁存：直接返回 --------------------
//     // 一旦确认过斑马线，后续帧不再进行扫描，直接返回成功
//     if (zebra_locked_) return 1;

//     // -------------------- 输入有效性检查 --------------------
//     // 使用 grab() 后生成的 ROI 边缘图 edges_roi_
//     const cv::Mat& edges = edges_roi_;
//     if (edges.empty() || edges.type() != CV_8UC1) {
//         // 输入异常，连续帧计数清零
//         zebra_consec_hit_ = 0;
//         return 0;
//     }

//     // -------------------- 参数修正 --------------------
//     // 防止非法参数导致死循环或逻辑错误
//     row_step = std::max(1, row_step);
//     consecutive_frames = std::max(1, consecutive_frames);

//     // -------------------- 扫描区域边界钳制 --------------------
//     // 确保扫描区域不越界
//     col_start = std::clamp(col_start, 0, edges.cols - 1);
//     col_end   = std::clamp(col_end,   0, edges.cols - 1);
//     row_start = std::clamp(row_start, 0, edges.rows - 1);
//     row_end   = std::clamp(row_end,   0, edges.rows - 1);

//     // 若起止顺序颠倒，则交换
//     if (col_start > col_end) std::swap(col_start, col_end);
//     if (row_start > row_end) std::swap(row_start, row_end);

//     // 无效扫描区域，直接返回
//     if (col_start >= col_end || row_start >= row_end) {
//         zebra_consec_hit_ = 0;
//         return 0;
//     }

//     // ==================== 单帧检测 ====================
//     // 在指定区域内，按 row_step 抽样扫描若干行
//     int hit_rows = 0;

//     for (int y = row_start; y <= row_end; y += row_step) {
//         // 取当前扫描行的像素指针
//         const uchar* p = edges.ptr<uchar>(y);

//         // 统计该行在 [col_start, col_end] 内的上升沿数量
//         // 只把像素值为 255 的位置视为有效边缘，忽略锥桶的 120
//         int rises = countRisesInRowRange_255Only(p, col_start, col_end);

//         // 若该行上升沿数量超过阈值，则认为该行命中
//         if (rises > rises_thresh) {
//             ++hit_rows;

//             // 单帧内命中行数已达标，提前退出，节省计算
//             if (hit_rows >= min_hit_rows) break;
//         }
//     }

//     // 当前帧是否满足“斑马线特征”判据
//     const bool frame_hit = (hit_rows >= min_hit_rows);

//     // ==================== 多帧确认 ====================
//     // 要求连续多帧都检测到，才最终确认斑马线
//     if (frame_hit) {
//         ++zebra_consec_hit_;
//         if (zebra_consec_hit_ >= consecutive_frames) {
//             // 达到连续帧要求，确认斑马线并锁存
//             zebra_locked_ = true;
//             return 1;
//         }
//     } else {
//         // 中断连续性，计数清零
//         zebra_consec_hit_ = 0;
//     }

//     // 尚未确认斑马线
//     return 0;
// }



// // =========================================================
// // 转向标志 ROI 边界工具
// // =========================================================
// static inline cv::Rect make_turn_roi_by_bounds(int W, int H,
//                                                int col_start, int col_end,
//                                                int row_start, int row_end)
// {
//     col_start = std::clamp(col_start, 0, W - 1);
//     col_end   = std::clamp(col_end,   0, W - 1);
//     row_start = std::clamp(row_start, 0, H - 1);
//     row_end   = std::clamp(row_end,   0, H - 1);

//     if (col_start > col_end) std::swap(col_start, col_end);
//     if (row_start > row_end) std::swap(row_start, row_end);

//     int w = col_end - col_start + 1;
//     int h = row_end - row_start + 1;
//     if (w <= 1 || h <= 1) return cv::Rect();

//     return cv::Rect(col_start, row_start, w, h);
// }

// // =========================================================
// // ✅ 转向标志检测：完全按本地预处理（raw_bgr->median->warp->HSV V拉伸）
// //    然后沿用原先工控机的“蓝色阈值+最大连通域+左右灰度和”判向 + vote/lock
// // =========================================================
// TurnDir UvcCamera::detectTurnSignByVote(int col_start, int col_end,
//                                         int row_start, int row_end,
//                                         bool reset)
// {
//     // 1) reset：清空状态
//     if (reset) {
//         turn_locked_ = false;
//         turn_locked_dir_ = TurnDir::Unknown;

//         turn_vote_started_ = false;
//         turn_vote_frames_ = 0;
//         turn_vote_left_cnt_ = 0;
//         turn_vote_right_cnt_ = 0;

//         return TurnDir::Unknown;
//     }

//     // 2) 锁存：锁死后不再检测
//     if (turn_locked_) return turn_locked_dir_;

//     // 3) 参数防御
//     TurnParams& p = turn_params_;
//     sanitize_turn_params(p);

//     // 4) 输入改为 raw_bgr（这里就是当前帧 frame_）
//     if (frame_.empty() || frame_.channels() != 3) return TurnDir::Unknown;

//     // 你当前系统强依赖 640x480（ROI/透视矩阵/mask 都按这个写死）
//     if (frame_.cols != 640 || frame_.rows != 480) return TurnDir::Unknown;

//     // 5) 本地同款预处理：median -> warp -> HSV只拉伸V -> 回BGR
//     preprocessForTurnLocalLike(frame_, buf_turn_warped_stretched_);
//     if (buf_turn_warped_stretched_.empty() || buf_turn_warped_stretched_.channels() != 3) {
//         return TurnDir::Unknown;
//     }

//     TurnDir frame_dir = TurnDir::Unknown;

//     // 6) 在“鸟瞰+V拉伸”的 BGR 上做 ROI 检测（ROI 坐标仍是鸟瞰图坐标）
//     const int W = buf_turn_warped_stretched_.cols;
//     const int H = buf_turn_warped_stretched_.rows;

//     cv::Rect roi = make_turn_roi_by_bounds(W, H, col_start, col_end, row_start, row_end);
//     if (!roi.empty()) {

//         cv::Mat roi_bgr = buf_turn_warped_stretched_(roi);

//         // 7) HSV 阈值分割蓝色
//         cv::Mat hsv, mask;
//         cv::cvtColor(roi_bgr, hsv, cv::COLOR_BGR2HSV);
//         cv::inRange(hsv,
//                     cv::Scalar(p.h_low,  p.s_low,  p.v_low),
//                     cv::Scalar(p.h_high, p.s_high, p.v_high),
//                     mask);

//         // 8) 形态学清理：腐蚀（与原工控机版保持一致）
//         if (p.erode_k > 1 && p.erode_iter > 0) {
//             cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, {p.erode_k, p.erode_k});
//             cv::erode(mask, mask, kernel, {-1,-1}, p.erode_iter);
//         }

//         // 9) 平滑 + 再二值
//         if (p.gaussian_k > 1) {
//             cv::GaussianBlur(mask, mask, {p.gaussian_k, p.gaussian_k}, p.gaussian_sigma);
//         }
//         cv::threshold(mask, mask, p.bin_thresh, 255, cv::THRESH_BINARY);

//         // 10) 找最大蓝块
//         std::vector<std::vector<cv::Point>> contours;
//         cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

//         if (!contours.empty()) {
//             auto max_it = std::max_element(
//                 contours.begin(), contours.end(),
//                 [](const auto& a, const auto& b) {
//                     return cv::contourArea(a) < cv::contourArea(b);
//                 });

//             double area = cv::contourArea(*max_it);

//             if (area >= p.min_blue_area) {
//                 cv::Rect box = cv::boundingRect(*max_it);
//                 box &= cv::Rect(0, 0, roi_bgr.cols, roi_bgr.rows);

//                 if (box.width > 2 && box.height > 2) {

//                     // 11) 裁剪标志区域
//                     cv::Mat sign_crop = roi_bgr(box);

//                     // 12) 灰度化
//                     cv::Mat out_sign_gray;
//                     cv::cvtColor(sign_crop, out_sign_gray, cv::COLOR_BGR2GRAY);

//                     // 13) 灰度图裁剪（可调参数）
//                     int W0 = out_sign_gray.cols;
//                     int H0 = out_sign_gray.rows;

//                     int x = p.trim_left;
//                     int y = p.trim_top;
//                     int w2 = W0 - p.trim_left - p.trim_right;
//                     int h2 = H0 - p.trim_top - p.trim_bottom;

//                     if (w2 > 2 && h2 > 2) {
//                         cv::Mat gray_trim = out_sign_gray(cv::Rect(x, y, w2, h2));

//                         // 14) 左右 1/3 灰度和判方向
//                         int w = gray_trim.cols;
//                         int h = gray_trim.rows;
//                         int one_third = w / 3;

//                         if (one_third > 0 && h > 0) {
//                             cv::Rect left_rect(0, 0, one_third, h);
//                             cv::Rect right_rect(w - one_third, 0, one_third, h);

//                             int left_sum  = (int)cv::sum(gray_trim(left_rect))[0];
//                             int right_sum = (int)cv::sum(gray_trim(right_rect))[0];
//                             int diff = std::abs(left_sum - right_sum);

//                             if (diff >= p.min_lr_diff) {
//                                 frame_dir = (left_sum > right_sum) ? TurnDir::Left : TurnDir::Right;
//                             }
//                         }
//                     }
//                 }
//             }
//         }
//     }

//     // 15) 固定帧投票：第一次识别到 Left/Right 才启动
//     if (!turn_vote_started_) {
//         if (frame_dir == TurnDir::Left || frame_dir == TurnDir::Right) {
//             turn_vote_started_ = true;
//             turn_vote_frames_ = 0;
//             turn_vote_left_cnt_ = 0;
//             turn_vote_right_cnt_ = 0;
//         } else {
//             return TurnDir::Unknown;
//         }
//     }

//     // 16) 窗口已启动：每帧占一个帧位（Unknown 也算帧数）
//     turn_vote_frames_++;
//     if (frame_dir == TurnDir::Left)  turn_vote_left_cnt_++;
//     if (frame_dir == TurnDir::Right) turn_vote_right_cnt_++;

//     // 17) 达到窗口：多数表决 + 锁存
//     if (turn_vote_frames_ >= p.vote_win_frames) {

//         int total = turn_vote_frames_;
//         int lcnt  = turn_vote_left_cnt_;
//         int rcnt  = turn_vote_right_cnt_;
//         int unk   = total - (lcnt + rcnt);

//         TurnDir voted = TurnDir::Unknown;
//         if (lcnt > rcnt) voted = TurnDir::Left;
//         else if (rcnt > lcnt) voted = TurnDir::Right;

//         std::cout << "[TURN_VOTE(local_like)] roi=(" << col_start << "," << col_end
//                   << "," << row_start << "," << row_end << ") "
//                   << "win=" << p.vote_win_frames
//                   << " left_cnt=" << lcnt
//                   << " right_cnt=" << rcnt
//                   << " unknown=" << unk
//                   << " voted=" << (voted==TurnDir::Left?"Left":voted==TurnDir::Right?"Right":"Unknown")
//                   << "\n";

//         // 清窗口
//         turn_vote_started_ = false;
//         turn_vote_frames_ = 0;
//         turn_vote_left_cnt_ = 0;
//         turn_vote_right_cnt_ = 0;

//         // 锁存：只有投出 Left/Right 才锁
//         if (voted == TurnDir::Left || voted == TurnDir::Right) {
//             turn_locked_ = true;
//             turn_locked_dir_ = voted;
//             std::cout << "[TURN_LOCKED] " << (voted==TurnDir::Left ? "Left" : "Right") << "\n";
//         }

//         return voted;
//     }

//     return TurnDir::Unknown;
// }



/*hcc 2025.11.25 测试   尝试把摄像头以UVC+opencv+MJPG方式打开
 * UvcCamera 类的实现文件
 * 使用 V4L2 接口打开 UVC 摄像头，设置 MJPG 编码以保证 30fps
 */
#include "uvc_camera.h"
#include <iostream>
#include <algorithm>
#include <cmath>


// ============================== 转向标志专用预处理（完全按本地流程） ==============================
// 本地流程：median(3) -> warpPerspective -> HSV -> 只拉伸V(2%~98%) -> HSV2BGR
void UvcCamera::preprocessForTurnLocalLike(const cv::Mat& raw_bgr, cv::Mat& turn_bgr_out) {
    turn_bgr_out.release();
    if (raw_bgr.empty() || raw_bgr.channels() != 3) return;

    // 1) median(3)
    cv::Mat median_blur;
    cv::medianBlur(raw_bgr, median_blur, 3);

    // 2) warpPerspective（尺寸用原图尺寸）
    cv::Mat warped_color;
    cv::warpPerspective(median_blur, warped_color, getPerspectiveMatrix(), raw_bgr.size());

    // 3) HSV
    cv::Mat hsv;
    cv::cvtColor(warped_color, hsv, cv::COLOR_BGR2HSV);

    std::vector<cv::Mat> ch;
    cv::split(hsv, ch); // H,S,V

    // 4) 只拉伸 V：2%~98% -> 0..255（本地参数）
    cv::Mat v_stretched;
    linearStretchPercentGrayU8(ch[2], v_stretched, 2.0, 98.0, 0.0, 255.0);
    ch[2] = v_stretched;

    cv::merge(ch, hsv);

    // 5) HSV -> BGR
    cv::cvtColor(hsv, turn_bgr_out, cv::COLOR_HSV2BGR);
}


/* -----------------------------斑马线上升沿统计（仅认255）-------------------------------- */
static inline int countRisesInRowRange_255Only(const uchar* row_ptr, int x0, int x1) {
    int rises = 0;
    int prev = (row_ptr[x0] == 255) ? 1 : 0;
    for (int x = x0 + 1; x <= x1; ++x) {
        int cur = (row_ptr[x] == 255) ? 1 : 0;  // 只认255，忽略120锥桶
        if (prev == 0 && cur == 1) ++rises;
        prev = cur;
    }
    return rises;
}


UvcCamera::UvcCamera(int index, int width, int height, int fps)
    : camera_index_(index), width_(width), height_(height), fps_(fps) {
    initPerspectiveMatrix();
}

// 文件路径构造：以视频文件作为数据源
UvcCamera::UvcCamera(const std::string& video_path, int fps)
    : camera_index_(0), width_(640), height_(480), fps_(fps), use_file_(true), video_path_(video_path) {
    initPerspectiveMatrix();
}

UvcCamera::~UvcCamera() {
    close();
}

bool UvcCamera::open() {
    if (use_file_) {
        cap_.open(video_path_);
        if (!cap_.isOpened()) {
            std::cerr << "[UvcCamera] 无法打开视频文件: " << video_path_ << "\n";
            return false;
        }
        std::cout << "[UvcCamera] 文件模式开启, path=" << video_path_ << "\n";
    } else {
        cap_.open(camera_index_, cv::CAP_V4L2);
        if (!cap_.isOpened()) {
            std::cerr << "[UvcCamera] 无法打开 /dev/video" << camera_index_ << "\n";
            return false;
        }

        cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));
        cap_.set(cv::CAP_PROP_FRAME_WIDTH,  width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
        cap_.set(cv::CAP_PROP_FPS,          fps_);
    }

    for (int i = 0; i < 8; ++i) cap_.grab();

    // ROI mask
    buf_mask_ = cv::Mat::zeros(cv::Size(640, 480), CV_8U);
    std::vector<cv::Point> pts{{10,0},{630,0},{455,480},{190,480}};
    cv::fillPoly(buf_mask_, std::vector<std::vector<cv::Point>>{pts},
                 cv::Scalar(255));

    kernel_dilate_ = cv::Mat::ones(5, 5, CV_8U);
    kernel_close_  = cv::getStructuringElement(cv::MORPH_RECT, {4,4});

    return true;
}


bool UvcCamera::grab() {
    if (!cap_.isOpened()) return false;

    if (!cap_.grab()) return false;
    if (!cap_.retrieve(frame_) || frame_.empty()) return false;

    // 文件模式下统一尺寸到 640x480，以适配后续固定 ROI 与透视矩阵
    if (use_file_) {
        if (frame_.cols != 640 || frame_.rows != 480) {
            cv::resize(frame_, frame_, cv::Size(640, 480));
            static bool log_once = false;
            if (!log_once) {
                std::cout << "[UvcCamera] 文件模式，已缩放到 640x480\n";
                log_once = true;
            }
        }
    }

    edges_roi_.release();

    if (frame_.cols == 640 && frame_.rows == 480 &&
        !buf_mask_.empty()) {
        deal_apply(frame_, edges_roi_);
        // 为转向标志调试准备：生成本地同款预处理结果以便可视化
        preprocessForTurnLocalLike(frame_, buf_turn_warped_stretched_);
    } else {
        static bool warn_once = false;
        if (!warn_once) {
            std::cerr << "[UvcCamera] 帧尺寸或 ROI mask 异常，跳过处理: size="
                      << frame_.cols << "x" << frame_.rows
                      << " mask_empty=" << buf_mask_.empty() << "\n";
            warn_once = true;
        }
    }

    return true;
}


const cv::Mat& UvcCamera::getFrame(int channel) const {
    if (channel == 0) return frame_;
    if (channel == 1) return edges_roi_;
    if (channel == 2) return buf_turn_warped_stretched_;
    return empty_;
}


void UvcCamera::close() {
    if (cap_.isOpened()) cap_.release();
}

bool UvcCamera::isOpened() const {
    return cap_.isOpened();
}


// =========================================================
// 总入口：跑道/斑马线预处理（原逻辑不动）
// =========================================================
void UvcCamera::deal_apply(const cv::Mat& raw_bgr, cv::Mat& edges_cropped) {
    if (raw_bgr.empty()) return;
    if (raw_bgr.cols != 640 || raw_bgr.rows != 480) return;

    if (buf_mask_.empty()) return;
    if (kernel_dilate_.empty() || kernel_close_.empty()) return;

    const cv::Size warp_size(raw_bgr.cols, raw_bgr.rows);

    // Step1
    step1_colorStretch(raw_bgr, buf_stretched_);

    // Step2
    step2_lowpass(buf_stretched_, buf_lowpass_);

    // Step3
    step3_bilateral(buf_lowpass_, buf_bilateral_);

    // 蓝色锥桶（斜视图）
    detectBlueConeMaskOnOblique(buf_bilateral_, buf_cone_src_);

    // 锥桶 mask 透视到鸟瞰（最近邻）
    cv::warpPerspective(buf_cone_src_, buf_cone_warp_, getPerspectiveMatrix(), warp_size,
                        cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));

    // Step4
    step4_warpPerspective(buf_bilateral_, buf_warped_, warp_size);

    // Step5
    step5_toGray(buf_warped_, buf_gray_);

    // Step6
    int white_threshold = 255;
    step6_adaptiveThreshold(buf_gray_, buf_thresholded_, white_threshold);

    // Step7
    step7_canny(buf_thresholded_, buf_edges_);

    // Step8/9 就地处理
    step8_dilate(buf_edges_);
    step9_close(buf_edges_);

    // Step11：按 mask 裁剪
    step11_cropByMask(buf_edges_, buf_mask_, edges_cropped);

    // 锥桶写入 edges_cropped，用 120 覆盖
    if (!buf_cone_warp_.empty()) {
        cv::Mat cone_roi;
        cv::bitwise_and(buf_cone_warp_, buf_mask_, cone_roi);
        edges_cropped.setTo(120, cone_roi);
    }
}


// ========================= Step 函数实现（顺序不变） =========================
void UvcCamera::step1_colorStretch(const cv::Mat& input, cv::Mat& output) {
    linearStretchColorPercent(input, output, 20.0, 98.0, 0.0, 255.0);
}

void UvcCamera::step2_lowpass(const cv::Mat& input, cv::Mat& output) {
    cv::GaussianBlur(input, output, cv::Size(3, 3), 1.0, 0);
}

void UvcCamera::step3_bilateral(const cv::Mat& input, cv::Mat& output) {
    cv::bilateralFilter(input, output, 5, 75, 75);
}

void UvcCamera::step4_warpPerspective(const cv::Mat& input, cv::Mat& output, const cv::Size& size) {
    cv::warpPerspective(input, output, getPerspectiveMatrix(), size);
}

void UvcCamera::step5_toGray(const cv::Mat& input, cv::Mat& gray) {
    cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
}

void UvcCamera::step6_adaptiveThreshold(const cv::Mat& gray, cv::Mat& binary, int& threshold) {
    threshold = 255;
    while (true) {
        cv::threshold(gray, binary, threshold, 255, cv::THRESH_BINARY);
        double sum_val = cv::sum(binary)[0];
        if (sum_val > 1200000.0) break;
        threshold -= 5;
        if (threshold < 0) {
            threshold = 0;
            break;
        }
    }
}

void UvcCamera::step7_canny(const cv::Mat& input, cv::Mat& edges) {
    cv::Canny(input, edges, 0, 150);
}

void UvcCamera::step8_dilate(cv::Mat& edges) {
    cv::dilate(edges, edges, kernel_dilate_, cv::Point(-1, -1), 2);
}

void UvcCamera::step9_close(cv::Mat& edges) {
    cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel_close_);
}

void UvcCamera::step10_makeRoiMask(cv::Mat& mask, const cv::Size& size) {
    mask = cv::Mat::zeros(size, CV_8U);
    std::vector<cv::Point> pts{{10, 0}, {630, 0}, {455, 480}, {190, 480}};
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(255));
}

void UvcCamera::step11_cropByMask(const cv::Mat& edges, const cv::Mat& mask, cv::Mat& edges_cropped) {
    cv::bitwise_and(edges, edges, edges_cropped, mask);
}


// =========================================================
// 内嵌替代 preprocess.* 的关键能力实现
// =========================================================
void UvcCamera::initPerspectiveMatrix() {
    perspective_matrix_ = (cv::Mat_<double>(3, 3) <<
        -0.9644909108034286, -2.750306112837905,  634.8686069511168,
        -2.444878230572388e-16, -5.706885184138652, 1236.69680700763,
         1.575672062473749e-18, -0.008571159461241413, 1.0);
}

void UvcCamera::linearStretchColorPercent(const cv::Mat& input_bgr, cv::Mat& output_bgr,
                                         double lower_percent, double upper_percent,
                                         double dst_min, double dst_max) {
    CV_Assert(!input_bgr.empty());
    CV_Assert(input_bgr.channels() == 3);

    cv::Mat ch[3];
    cv::split(input_bgr, ch);

    for (int i = 0; i < 3; ++i) {
        cv::Mat u8;
        if (ch[i].type() != CV_8U) ch[i].convertTo(u8, CV_8U);
        else u8 = ch[i];

        cv::Mat stretched_u8;
        linearStretchPercentGrayU8(u8, stretched_u8, lower_percent, upper_percent, dst_min, dst_max);
        ch[i] = stretched_u8;
    }

    cv::merge(ch, 3, output_bgr);
}

void UvcCamera::linearStretchPercentGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
                                          double lower_percent, double upper_percent,
                                          double dst_min, double dst_max) {
    CV_Assert(!input_u8.empty());
    CV_Assert(input_u8.type() == CV_8U);
    CV_Assert(input_u8.channels() == 1);

    const int total = input_u8.rows * input_u8.cols;
    int counts[256] = {0};

    for (int r = 0; r < input_u8.rows; ++r) {
        const uchar* row = input_u8.ptr<uchar>(r);
        for (int c = 0; c < input_u8.cols; ++c) {
            counts[row[c]]++;
        }
    }

    int lower_target = static_cast<int>(std::round(lower_percent / 100.0 * total));
    int upper_target = static_cast<int>(std::round(upper_percent / 100.0 * total));
    lower_target = std::clamp(lower_target, 0, total - 1);
    upper_target = std::clamp(upper_target, 0, total - 1);

    int cumulative = 0;
    int src_min = 0;
    for (int i = 0; i < 256; ++i) {
        cumulative += counts[i];
        if (cumulative > lower_target) { src_min = i; break; }
    }

    cumulative = 0;
    int src_max = 255;
    for (int i = 0; i < 256; ++i) {
        cumulative += counts[i];
        if (cumulative > upper_target) { src_max = i; break; }
    }

    if (src_max == src_min) {
        src_max = std::min(255, src_min + 1);
    }

    linearStretchGrayU8(input_u8, output_u8,
                        static_cast<double>(src_min),
                        static_cast<double>(src_max),
                        dst_min, dst_max);
}

void UvcCamera::linearStretchGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
                                    double src_min, double src_max,
                                    double dst_min, double dst_max) {
    CV_Assert(!input_u8.empty());
    CV_Assert(input_u8.type() == CV_8U);
    CV_Assert(input_u8.channels() == 1);
    CV_Assert(src_max > src_min);
    CV_Assert(dst_max > dst_min);

    cv::Mat temp64;
    input_u8.convertTo(temp64, CV_64F);

    double scale = (dst_max - dst_min) / (src_max - src_min);
    temp64 = (temp64 - src_min) * scale + dst_min;

    cv::min(temp64, dst_max, temp64);
    cv::max(temp64, dst_min, temp64);

    temp64.convertTo(output_u8, CV_8U);
}


void UvcCamera::detectBlueConeMaskOnOblique(const cv::Mat& bgr, cv::Mat& cone_mask_u8) {
    cone_mask_u8.release();
    if (bgr.empty() || bgr.channels() != 3) return;

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    const cv::Scalar lower_blue(100, 80, 40);
    const cv::Scalar upper_blue(130, 255, 255);

    cv::inRange(hsv, lower_blue, upper_blue, cone_mask_u8);

    cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(cone_mask_u8, cone_mask_u8, cv::MORPH_OPEN,  k);
    cv::morphologyEx(cone_mask_u8, cone_mask_u8, cv::MORPH_CLOSE, k);
}


// =========================================================
// 斑马线检测（原逻辑不动）
// =========================================================
int UvcCamera::detectZebraByRises(int col_start, int col_end,
                                 int row_start, int row_end,
                                 int row_step,
                                 int rises_thresh,
                                 int min_hit_rows,
                                 int consecutive_frames,
                                 bool reset) {
    if (reset) {
        zebra_locked_ = false;
        zebra_consec_hit_ = 0;
        return 0;
    }

    if (zebra_locked_) return 1;

    const cv::Mat& edges = edges_roi_;
    if (edges.empty() || edges.type() != CV_8UC1) {
        zebra_consec_hit_ = 0;
        return 0;
    }

    row_step = std::max(1, row_step);
    consecutive_frames = std::max(1, consecutive_frames);

    col_start = std::clamp(col_start, 0, edges.cols - 1);
    col_end   = std::clamp(col_end,   0, edges.cols - 1);
    row_start = std::clamp(row_start, 0, edges.rows - 1);
    row_end   = std::clamp(row_end,   0, edges.rows - 1);

    if (col_start > col_end) std::swap(col_start, col_end);
    if (row_start > row_end) std::swap(row_start, row_end);

    if (col_start >= col_end || row_start >= row_end) {
        zebra_consec_hit_ = 0;
        return 0;
    }

    int hit_rows = 0;
    for (int y = row_start; y <= row_end; y += row_step) {
        const uchar* p = edges.ptr<uchar>(y);
        int rises = countRisesInRowRange_255Only(p, col_start, col_end);
        if (rises > rises_thresh) {
            ++hit_rows;
            if (hit_rows >= min_hit_rows) break;
        }
    }

    const bool frame_hit = (hit_rows >= min_hit_rows);

    if (frame_hit) {
        ++zebra_consec_hit_;
        if (zebra_consec_hit_ >= consecutive_frames) {
            zebra_locked_ = true;
            return 1;
        }
    } else {
        zebra_consec_hit_ = 0;
    }

    return 0;
}


// =========================================================
// 转向标志 ROI 边界工具
// =========================================================
static inline cv::Rect make_turn_roi_by_bounds(int W, int H,
                                               int col_start, int col_end,
                                               int row_start, int row_end)
{
    col_start = std::clamp(col_start, 0, W - 1);
    col_end   = std::clamp(col_end,   0, W - 1);
    row_start = std::clamp(row_start, 0, H - 1);
    row_end   = std::clamp(row_end,   0, H - 1);

    if (col_start > col_end) std::swap(col_start, col_end);
    if (row_start > row_end) std::swap(row_start, row_end);

    int w = col_end - col_start + 1;
    int h = row_end - row_start + 1;
    if (w <= 1 || h <= 1) return cv::Rect();

    return cv::Rect(col_start, row_start, w, h);
}


// =========================================================
// 转向标志检测：本地预处理 + 蓝色阈值 + 最大连通域 + 灰度左右和 + vote/lock
// =========================================================
TurnDir UvcCamera::detectTurnSignByVote(int col_start, int col_end,
                                        int row_start, int row_end,
                                        bool reset)
{
    if (reset) {
        turn_locked_ = false;
        turn_locked_dir_ = TurnDir::Unknown;

        turn_vote_started_ = false;
        turn_vote_frames_ = 0;
        turn_vote_left_cnt_ = 0;
        turn_vote_right_cnt_ = 0;

        return TurnDir::Unknown;
    }

    if (turn_locked_) return turn_locked_dir_;

    TurnParams& p = turn_params_;
    sanitize_turn_params(p);

    if (frame_.empty() || frame_.channels() != 3) return TurnDir::Unknown;
    if (frame_.cols != 640 || frame_.rows != 480) return TurnDir::Unknown;

    // 本地同款预处理
    preprocessForTurnLocalLike(frame_, buf_turn_warped_stretched_);
    if (buf_turn_warped_stretched_.empty() || buf_turn_warped_stretched_.channels() != 3) {
        return TurnDir::Unknown;
    }

    TurnDir frame_dir = TurnDir::Unknown;

    const int W = buf_turn_warped_stretched_.cols;
    const int H = buf_turn_warped_stretched_.rows;

    cv::Rect roi = make_turn_roi_by_bounds(W, H, col_start, col_end, row_start, row_end);
    if (!roi.empty()) {
        cv::Mat roi_bgr = buf_turn_warped_stretched_(roi).clone();

        cv::Mat hsv, mask;
        cv::cvtColor(roi_bgr, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv,
                    cv::Scalar(p.h_low,  p.s_low,  p.v_low),
                    cv::Scalar(p.h_high, p.s_high, p.v_high),
                    mask);

        if (p.erode_k > 1 && p.erode_iter > 0) {
            cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, {p.erode_k, p.erode_k});
            cv::erode(mask, mask, kernel, {-1,-1}, p.erode_iter);
        }

        if (p.gaussian_k > 1) {
            cv::GaussianBlur(mask, mask, {p.gaussian_k, p.gaussian_k}, p.gaussian_sigma);
        }
        cv::threshold(mask, mask, p.bin_thresh, 255, cv::THRESH_BINARY);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (!contours.empty()) {
            auto max_it = std::max_element(
                contours.begin(), contours.end(),
                [](const auto& a, const auto& b) { return cv::contourArea(a) < cv::contourArea(b); });

            double area = cv::contourArea(*max_it);

            if (area >= p.min_blue_area) {
                cv::Rect box = cv::boundingRect(*max_it);
                box &= cv::Rect(0, 0, roi_bgr.cols, roi_bgr.rows);

                if (box.width > 2 && box.height > 2) {
                    cv::Mat sign_crop = roi_bgr(box);

                    cv::Mat out_sign_gray;
                    cv::cvtColor(sign_crop, out_sign_gray, cv::COLOR_BGR2GRAY);

                    int W0 = out_sign_gray.cols;
                    int H0 = out_sign_gray.rows;

                    int x = p.trim_left;
                    int y = p.trim_top;
                    int w2 = W0 - p.trim_left - p.trim_right;
                    int h2 = H0 - p.trim_top - p.trim_bottom;

                    if (w2 > 2 && h2 > 2) {
                        cv::Mat gray_trim = out_sign_gray(cv::Rect(x, y, w2, h2));

                        int w = gray_trim.cols;
                        int h = gray_trim.rows;
                        int one_third = w / 3;

                        if (one_third > 0 && h > 0) {
                            cv::Rect left_rect(0, 0, one_third, h);
                            cv::Rect right_rect(w - one_third, 0, one_third, h);

                            int left_sum  = (int)cv::sum(gray_trim(left_rect))[0];
                            int right_sum = (int)cv::sum(gray_trim(right_rect))[0];
                            int diff = std::abs(left_sum - right_sum);

                            if (diff >= p.min_lr_diff) {
                                frame_dir = (left_sum > right_sum) ? TurnDir::Left : TurnDir::Right;
                            }
                        }
                    }
                }
            }
        }
    }

    // vote：第一次识别到 Left/Right 才启动
    if (!turn_vote_started_) {
        if (frame_dir == TurnDir::Left || frame_dir == TurnDir::Right) {
            turn_vote_started_ = true;
            turn_vote_frames_ = 0;
            turn_vote_left_cnt_ = 0;
            turn_vote_right_cnt_ = 0;
        } else {
            return TurnDir::Unknown;
        }
    }

    turn_vote_frames_++;
    if (frame_dir == TurnDir::Left)  turn_vote_left_cnt_++;
    if (frame_dir == TurnDir::Right) turn_vote_right_cnt_++;

    if (turn_vote_frames_ >= p.vote_win_frames) {
        int total = turn_vote_frames_;
        int lcnt  = turn_vote_left_cnt_;
        int rcnt  = turn_vote_right_cnt_;
        int unk   = total - (lcnt + rcnt);

        TurnDir voted = TurnDir::Unknown;
        if (lcnt > rcnt) voted = TurnDir::Left;
        else if (rcnt > lcnt) voted = TurnDir::Right;

        std::cout << "[TURN_VOTE(local_like)] roi=(" << col_start << "," << col_end
                  << "," << row_start << "," << row_end << ") "
                  << "win=" << p.vote_win_frames
                  << " left_cnt=" << lcnt
                  << " right_cnt=" << rcnt
                  << " unknown=" << unk
                  << " voted=" << (voted==TurnDir::Left?"Left":voted==TurnDir::Right?"Right":"Unknown")
                  << "\n";

        turn_vote_started_ = false;
        turn_vote_frames_ = 0;
        turn_vote_left_cnt_ = 0;
        turn_vote_right_cnt_ = 0;

        if (voted == TurnDir::Left || voted == TurnDir::Right) {
            turn_locked_ = true;
            turn_locked_dir_ = voted;
            std::cout << "[TURN_LOCKED] " << (voted==TurnDir::Left ? "Left" : "Right") << "\n";
        }

        return voted;
    }

    return TurnDir::Unknown;
}
