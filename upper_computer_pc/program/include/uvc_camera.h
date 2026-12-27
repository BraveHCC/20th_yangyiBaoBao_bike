// /*hcc 2025.11.25 测试   尝试把摄像头以UVC+opencv+MJPG方式打开
//  * UvcCamera 类的头文件
//  * 使用 V4L2 接口打开 UVC 摄像头，设置 MJPG 编码以保证 30fps
//  */
// #pragma once

// #include <opencv2/opencv.hpp>
// #include "icamera.h"
// #include <vector>
// #include <algorithm>


// struct TurnParams {
//     int vote_win_frames = 100;

//     int h_low  = 90;
//     int s_low  = 50;
//     int v_low  = 50;
//     int h_high = 130;
//     int s_high = 255;
//     int v_high = 255;

//     int erode_k    = 3;
//     int erode_iter = 1;
//     int gaussian_k = 3;
//     double gaussian_sigma = 1.0;
//     int bin_thresh = 30;

//     double min_blue_area = 700.0;
//     int    min_lr_diff   = 20;

//     int trim_top    = 5;
//     int trim_bottom = 5;
//     int trim_left   = 3;
//     int trim_right  = 3;
// };

// static inline void sanitize_turn_params(TurnParams& p) {
//     p.vote_win_frames = std::max(1, p.vote_win_frames);

//     p.erode_k = std::max(1, p.erode_k);
//     if (p.erode_k % 2 == 0) p.erode_k += 1;

//     p.gaussian_k = std::max(1, p.gaussian_k);
//     if (p.gaussian_k % 2 == 0) p.gaussian_k += 1;

//     p.erode_iter    = std::max(0, p.erode_iter);
//     p.bin_thresh    = std::clamp(p.bin_thresh, 0, 255);
//     p.min_lr_diff   = std::max(0, p.min_lr_diff);
//     p.min_blue_area = std::max(0.0, p.min_blue_area);

//     p.trim_top    = std::max(0, p.trim_top);
//     p.trim_bottom = std::max(0, p.trim_bottom);
//     p.trim_left   = std::max(0, p.trim_left);
//     p.trim_right  = std::max(0, p.trim_right);
// }



// /**
//  * @brief UVC 摄像头类（RGB 彩色图像采集 + 图像预处理）
//  * 职责：
//  * 1) 通过 UVC + OpenCV 采集 RGB 图像
//  * 2) 按固定顺序完成图像预处理流程（与 main_pre 保持一致）
//  * 3) 不负责视频/图像保存
//  */
// class UvcCamera : public ICamera {
// public:
//     UvcCamera(int index = 0, int width = 640, int height = 480, int fps = 30);
//     // 新增：使用视频文件路径的构造函数
//     explicit UvcCamera(const std::string& video_path, int fps = 30);
//     ~UvcCamera() override;

//     // ===== ICamera 接口 =====
//     bool open() override;
//     bool grab() override;
//     const cv::Mat& getFrame(int channel = 0) const override;
//     void close() override;
//     bool isOpened() const override;


//     // ================= 斑马线检测接口 =================
//     // 斑马线检测：抽样 + 连续帧确认 + 锁存（确认后不再扫描）
//     int detectZebraByRises(int col_start, int col_end,
//                         int row_start, int row_end,
//                         int row_step,
//                         int rises_thresh,
//                         int min_hit_rows,
//                         int consecutive_frames,
//                         bool reset=false);
//     // ================= 转向标志检测接口 =================
//     TurnDir detectTurnSignByVote(int col_start, int col_end,
//                                  int row_start, int row_end,
//                                  bool reset=false) override;



//     // bool preprocess(cv::Mat& out) override;

// private:
//     // ===== 预处理总入口 =====
//     /**
//      * @brief 对单帧 RGB 图像执行完整的预处理流程（总入口）
//      * @param raw_bgr       输入原始 RGB 图像（BGR 顺序）
//      * @param edges_cropped 输出最终处理结果（ROI 内边缘图）
//      */
//     void deal_apply(const cv::Mat& raw_bgr, cv::Mat& edges_cropped);

//     // ===== 图像处理步骤（严格按原 main_pre 顺序）=====
//     void step1_colorStretch(const cv::Mat& input, cv::Mat& output);                // Step1：彩色百分比拉伸
//     void step2_lowpass(const cv::Mat& input, cv::Mat& output);                     // Step2：低通滤波（高斯）
//     void step3_bilateral(const cv::Mat& input, cv::Mat& output);                   // Step3：双边滤波
//     void step4_warpPerspective(const cv::Mat& input, cv::Mat& output,
//                                const cv::Size& size);                              // Step4：透视变换
//     void step5_toGray(const cv::Mat& input, cv::Mat& gray);                        // Step5：转灰度
//     void step6_adaptiveThreshold(const cv::Mat& gray, cv::Mat& binary,
//                                  int& threshold);                                  // Step6：循环阈值二值化
//     void step7_canny(const cv::Mat& input, cv::Mat& edges);                        // Step7：Canny
//     void step8_dilate(cv::Mat& edges);                                             // Step8：膨胀
//     void step9_close(cv::Mat& edges);                                              // Step9：闭运算
//     void step10_makeRoiMask(cv::Mat& mask, const cv::Size& size);                  // Step10：ROI mask
//     void step11_cropByMask(const cv::Mat& edges, const cv::Mat& mask,
//                            cv::Mat& edges_cropped);                                // Step11：按 mask 裁剪


//     // ===== 内嵌替代 preprocess.* 的关键能力 =====
//     void initPerspectiveMatrix();                                                  // 初始化透视矩阵
//     const cv::Mat& getPerspectiveMatrix() const { return perspective_matrix_; }
//     void linearStretchColorPercent(const cv::Mat& input_bgr, cv::Mat& output_bgr,
//                                    double lower_percent, double upper_percent,
//                                    double dst_min, double dst_max);

//     void linearStretchPercentGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
//                                     double lower_percent, double upper_percent,
//                                     double dst_min, double dst_max);

//     void linearStretchGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
//                              double src_min, double src_max,
//                              double dst_min, double dst_max);                // 灰度线性拉伸

//     // [新增] 蓝色锥桶检测：在斜视图 buf_bilateral_ 上做，输出 0/255 mask
//     void detectBlueConeMaskOnOblique(const cv::Mat& bgr, cv::Mat& cone_mask_u8);
//     // ✅ 新增：转向标志专用预处理（完全按本地流程）
//     // median(3) -> warpPerspective -> HSV -> 只拉伸V(2%~98%) -> HSV2BGR
//     void preprocessForTurnLocalLike(const cv::Mat& raw_bgr, cv::Mat& turn_bgr_out);

// private:
//     // ===== 摄像头 =====
//     cv::VideoCapture cap_;
//     int camera_index_;
//     int width_;
//     int height_;
//     int fps_;
//     // 文件模式
//     bool use_file_ = false;
//     std::string video_path_;
//     // ===== 输出缓存 =====
//     cv::Mat frame_;        // channel 0：原始 BGR
//     cv::Mat edges_roi_;    // channel 1：预处理结果
//     cv::Mat empty_;        // 非法 channel 占位


//     // ===== 预处理缓存 =====
//     cv::Mat buf_stretched_;
//     cv::Mat buf_lowpass_;
//     cv::Mat buf_bilateral_;
//     cv::Mat buf_warped_;
//     cv::Mat buf_gray_;
//     cv::Mat buf_thresholded_;
//     cv::Mat buf_edges_;
//     cv::Mat buf_mask_;
//     // [新增] 锥桶 mask：斜视 & 鸟瞰
//     cv::Mat buf_cone_src_;     // oblique (0/255)
//     cv::Mat buf_cone_warp_;    // birdview (0/255)

//     // ================= 斑马线检测状态（跨帧）=================
//     bool zebra_locked_ = false;   // 一旦确认就锁存：后续不再扫描
//     int  zebra_consec_hit_ = 0;   // 连续命中帧数
//     // ================= 斑马线检测状态（跨帧）=================

//     // ===== 转向标志：本地流程预处理缓存（新增）=====
//     cv::Mat buf_turn_warped_stretched_;   // median + warp + (HSV V-stretch) -> BGR

//     // ============ 转向标志参数（可调）============
//     TurnParams turn_params_;
//     // ============ 转向标志投票/锁存（跨帧）============
//     bool turn_locked_ = false;
//     TurnDir turn_locked_dir_ = TurnDir::Unknown;

//     bool turn_vote_started_ = false;
//     int  turn_vote_frames_ = 0;
//     int  turn_vote_left_cnt_ = 0;
//     int  turn_vote_right_cnt_ = 0;
//     // ============ 转向标志投票/锁存（跨帧）============
//     cv::Mat kernel_dilate_;
//     cv::Mat kernel_close_;
//     cv::Mat perspective_matrix_;
// };
/**
 * @file uvc_camera.h
 * @brief UVC 摄像头采集与图像处理类定义
 *
 * 功能概览：
 * 1) 通过 UVC + OpenCV 采集彩色 BGR 图像
 * 2) 执行跑道 / 斑马线检测所需的完整预处理流程
 * 3) 执行转向标志检测（本地同款预处理 + 投票锁存）
 *
 * 注意：
 * - 该类不负责图像保存
 * - 所有算法均假定输入分辨率为 640x480
 */

#pragma once

#include <opencv2/opencv.hpp>
#include "icamera.h"
#include <vector>
#include <algorithm>


/**
 * @brief 转向标志检测参数集合
 *
 * 说明：
 * - 这些参数决定“蓝色区域提取 + 方向判定 + 投票确认”的行为
 * - 参数设计为可在线调整（但 sanitize 会保证合法性）
 */
struct TurnParams {
    int vote_win_frames = 100;   ///< 投票窗口长度（帧数）

    // HSV 蓝色阈值
    int h_low  = 90;
    int s_low  = 50;
    int v_low  = 50;
    int h_high = 130;
    int s_high = 255;
    int v_high = 255;

    // 形态学 & 平滑
    int erode_k    = 3;          ///< 腐蚀核尺寸（奇数）
    int erode_iter = 1;          ///< 腐蚀次数
    int gaussian_k = 3;          ///< 高斯核尺寸（奇数）
    double gaussian_sigma = 1.0;
    int bin_thresh = 30;         ///< 再二值化阈值

    // 判定阈值
    double min_blue_area = 700.0; ///< 最小蓝色连通域面积
    int    min_lr_diff   = 20;    ///< 左右灰度和最小差值

    // 标志内部裁剪
    int trim_top    = 5;
    int trim_bottom = 5;
    int trim_left   = 3;
    int trim_right  = 3;
};


/**
 * @brief 对 TurnParams 做防御性修正，防止非法参数
 */
static inline void sanitize_turn_params(TurnParams& p) {
    p.vote_win_frames = std::max(1, p.vote_win_frames);

    p.erode_k = std::max(1, p.erode_k);
    if (p.erode_k % 2 == 0) p.erode_k += 1;

    p.gaussian_k = std::max(1, p.gaussian_k);
    if (p.gaussian_k % 2 == 0) p.gaussian_k += 1;

    p.erode_iter    = std::max(0, p.erode_iter);
    p.bin_thresh    = std::clamp(p.bin_thresh, 0, 255);
    p.min_lr_diff   = std::max(0, p.min_lr_diff);
    p.min_blue_area = std::max(0.0, p.min_blue_area);

    p.trim_top    = std::max(0, p.trim_top);
    p.trim_bottom = std::max(0, p.trim_bottom);
    p.trim_left   = std::max(0, p.trim_left);
    p.trim_right  = std::max(0, p.trim_right);
}


/**
 * @brief UVC 摄像头类（采集 + 跑道/斑马线/转向标志检测）
 *
 * 职责划分：
 * - 摄像头采集（UVC / 文件）
 * - 跑道 & 斑马线：完整边缘预处理 + 检测
 * - 转向标志：本地同款预处理 + 蓝色检测 + 投票锁存
 */
class UvcCamera : public ICamera {
public:
    /// 使用真实摄像头
    UvcCamera(int index = 0, int width = 640, int height = 480, int fps = 30);

    /// 使用视频文件作为输入
    explicit UvcCamera(const std::string& video_path, int fps = 30);

    ~UvcCamera() override;

    // ===== ICamera 接口 =====
    bool open() override;                       ///< 打开摄像头 / 文件
    bool grab() override;                       ///< 抓取一帧并处理
    const cv::Mat& getFrame(int channel = 0) const override;
    void close() override;
    bool isOpened() const override;

    // ===== 斑马线检测 =====
    int detectZebraByRises(int col_start, int col_end,
                           int row_start, int row_end,
                           int row_step,
                           int rises_thresh,
                           int min_hit_rows,
                           int consecutive_frames,
                           bool reset=false);

    // ===== 转向标志检测（投票 + 锁存）=====
    TurnDir detectTurnSignByVote(int col_start, int col_end,
                                 int row_start, int row_end,
                                 bool reset=false) override;

private:
    // ==================== 跑道/斑马线预处理 ====================
    void deal_apply(const cv::Mat& raw_bgr, cv::Mat& edges_cropped);

    void step1_colorStretch(const cv::Mat& input, cv::Mat& output);
    void step2_lowpass(const cv::Mat& input, cv::Mat& output);
    void step3_bilateral(const cv::Mat& input, cv::Mat& output);
    void step4_warpPerspective(const cv::Mat& input, cv::Mat& output, const cv::Size& size);
    void step5_toGray(const cv::Mat& input, cv::Mat& gray);
    void step6_adaptiveThreshold(const cv::Mat& gray, cv::Mat& binary, int& threshold);
    void step7_canny(const cv::Mat& input, cv::Mat& edges);
    void step8_dilate(cv::Mat& edges);
    void step9_close(cv::Mat& edges);
    void step10_makeRoiMask(cv::Mat& mask, const cv::Size& size);
    void step11_cropByMask(const cv::Mat& edges, const cv::Mat& mask, cv::Mat& edges_cropped);

    // ==================== 通用工具 ====================
    void initPerspectiveMatrix();
    const cv::Mat& getPerspectiveMatrix() const { return perspective_matrix_; }

    void linearStretchColorPercent(const cv::Mat& input_bgr, cv::Mat& output_bgr,
                                   double lower_percent, double upper_percent,
                                   double dst_min, double dst_max);

    void linearStretchPercentGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
                                    double lower_percent, double upper_percent,
                                    double dst_min, double dst_max);

    void linearStretchGrayU8(const cv::Mat& input_u8, cv::Mat& output_u8,
                             double src_min, double src_max,
                             double dst_min, double dst_max);

    void detectBlueConeMaskOnOblique(const cv::Mat& bgr, cv::Mat& cone_mask_u8);

    // ==================== 转向标志专用预处理 ====================
    /**
     * @brief 完全复现本地转向标志预处理流程
     *
     * raw_bgr
     *   → median(3)
     *   → warpPerspective
     *   → HSV
     *   → V 通道百分位拉伸（2%~98%）
     *   → HSV2BGR
     */
    void preprocessForTurnLocalLike(const cv::Mat& raw_bgr, cv::Mat& turn_bgr_out);

private:
    // ==================== 摄像头 ====================
    cv::VideoCapture cap_;
    int camera_index_;
    int width_;
    int height_;
    int fps_;

    bool use_file_ = false;
    std::string video_path_;

    // ==================== 输出缓存 ====================
    cv::Mat frame_;        ///< 原始 BGR
    cv::Mat edges_roi_;    ///< 跑道/斑马线边缘
    cv::Mat empty_;

    // ==================== 预处理缓存 ====================
    cv::Mat buf_stretched_;
    cv::Mat buf_lowpass_;
    cv::Mat buf_bilateral_;
    cv::Mat buf_warped_;
    cv::Mat buf_gray_;
    cv::Mat buf_thresholded_;
    cv::Mat buf_edges_;
    cv::Mat buf_mask_;

    cv::Mat buf_cone_src_;
    cv::Mat buf_cone_warp_;

    // ==================== 斑马线状态 ====================
    bool zebra_locked_ = false;
    int  zebra_consec_hit_ = 0;

    // ==================== 转向标志缓存 & 状态 ====================
    cv::Mat buf_turn_warped_stretched_;

    TurnParams turn_params_;

    bool turn_locked_ = false;
    TurnDir turn_locked_dir_ = TurnDir::Unknown;

    bool turn_vote_started_ = false;
    int  turn_vote_frames_ = 0;
    int  turn_vote_left_cnt_ = 0;
    int  turn_vote_right_cnt_ = 0;

    // ==================== 结构元素 ====================
    cv::Mat kernel_dilate_;
    cv::Mat kernel_close_;
    cv::Mat perspective_matrix_;
};
