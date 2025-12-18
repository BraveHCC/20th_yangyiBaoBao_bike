
#pragma once
#include <opencv2/opencv.hpp>

// 类：ImagePreprocessor —— 封装透视变换与常用滤波、边缘检测流程
class ImagePreprocessor {
public:
    ImagePreprocessor();

    void setPerspectiveMatrix(const cv::Mat &matrix);

    void preprocess(const cv::Mat &input,
                    const cv::Size &output_size,
                    int median_kernel,
                    int bilateral_diameter,
                    double bilateral_sigma_color,
                    double bilateral_sigma_space,
                    double binary_threshold,
                    double canny_low,
                    double canny_high,
                    cv::Mat &warped_color,
                    cv::Mat &warped_gray,
                    cv::Mat &edges) const;

    void applyLowpassFilter(const cv::Mat &input,
                            cv::Mat &output,
                            int kernel_size,
                            double sigma) const;

    void applyLinearStretch(const cv::Mat &input,
                            cv::Mat &output,
                            double src_min,
                            double src_max,
                            double dst_min,
                            double dst_max) const;

    void applyLinearStretchPercent(const cv::Mat &input,
                                   cv::Mat &output,
                                   double lower_percent,
                                   double upper_percent,
                                   double dst_min,
                                   double dst_max) const;

    void applyLinearStretchColor(const cv::Mat &input,
                                 cv::Mat &output,
                                 double src_min,
                                 double src_max,
                                 double dst_min,
                                 double dst_max) const;

    void applyLinearStretchColorPercent(const cv::Mat &input,
                                        cv::Mat &output,
                                        double lower_percent,
                                        double upper_percent,
                                        double dst_min,
                                        double dst_max) const;

    const cv::Mat &getPerspectiveMatrix() const { return perspective_matrix_; }
    const cv::Mat &getInversePerspectiveMatrix() const { return inverse_perspective_matrix_; }

private:
    cv::Mat perspective_matrix_;
    cv::Mat inverse_perspective_matrix_;
    bool has_perspective_;
};

// ====================== 斑马线检测（抽样 + 连续帧确认 + 锁存） ======================

struct ZebraParams {
    int col_start = 160;
    int col_end   = 440;
    int row_start = 200;
    int row_end   = 450;

    int row_step = 3;              // 抽样步长
    int rises_thresh = 8;          // 上升沿阈值
    int min_hit_rows = 10;         // 单帧命中行数阈值
    int consecutive_frames = 5;    // 连续命中帧数确认
};

class ZebraDetector {
public:
    explicit ZebraDetector(ZebraParams p = {}) : p_(p) {}
    void reset();
    // 返回：true=已确认斑马线（锁存后一直 true）
    // debug_draw：可视化画到 debug_draw 上（可以传 nullptr）
    bool update(const cv::Mat& edges_cropped, cv::Mat* debug_draw = nullptr);

private:
    ZebraParams p_;
    bool locked_ = false;
    int consec_hit_ = 0;
};
