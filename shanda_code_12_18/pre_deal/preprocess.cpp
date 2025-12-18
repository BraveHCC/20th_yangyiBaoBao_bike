

#include "preprocess.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

// ==================== ImagePreprocessor ====================

ImagePreprocessor::ImagePreprocessor()
    : has_perspective_(true) {
    perspective_matrix_ = (cv::Mat_<double>(3, 3) <<
        -0.9644909108034286, -2.750306112837905, 634.8686069511168,
        -2.444878230572388e-16, -5.706885184138652, 1236.69680700763,
        1.575672062473749e-18, -0.008571159461241413, 1.0);
    inverse_perspective_matrix_ = perspective_matrix_.inv();
}

void ImagePreprocessor::setPerspectiveMatrix(const cv::Mat &matrix) {
    if (matrix.empty() || matrix.rows != 3 || matrix.cols != 3) {
        throw std::invalid_argument("Perspective matrix must be 3x3.");
    }
    perspective_matrix_ = matrix.clone();
    inverse_perspective_matrix_ = perspective_matrix_.inv();
    has_perspective_ = true;
}

void ImagePreprocessor::preprocess(const cv::Mat &input,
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
                                   cv::Mat &edges) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (output_size.width <= 0 || output_size.height <= 0) {
        throw std::invalid_argument("Output size must be positive.");
    }
    if (median_kernel % 2 == 0 || median_kernel <= 1) {
        throw std::invalid_argument("Median kernel must be an odd number > 1.");
    }

    cv::Mat blurred;
    cv::medianBlur(input, blurred, median_kernel);

    if (bilateral_diameter > 0) {
        cv::Mat bilateral;
        cv::bilateralFilter(blurred, bilateral, bilateral_diameter,
                            bilateral_sigma_color, bilateral_sigma_space);
        blurred = bilateral;
    }

    cv::warpPerspective(blurred, warped_color, perspective_matrix_, output_size);
    cv::cvtColor(warped_color, warped_gray, cv::COLOR_BGR2GRAY);

    cv::Mat thresholded;
    cv::threshold(warped_gray, thresholded, binary_threshold, 255, cv::THRESH_BINARY);

    cv::Canny(thresholded, edges, canny_low, canny_high);
}

void ImagePreprocessor::applyLowpassFilter(const cv::Mat &input,
                                           cv::Mat &output,
                                           int kernel_size,
                                           double sigma) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (kernel_size % 2 == 0 || kernel_size <= 1) {
        throw std::invalid_argument("Lowpass kernel must be an odd number > 1.");
    }
    if (sigma <= 0.0) throw std::invalid_argument("Lowpass sigma must be positive.");
    cv::GaussianBlur(input, output, cv::Size(kernel_size, kernel_size), sigma, 0);
}

void ImagePreprocessor::applyLinearStretch(const cv::Mat &input,
                                           cv::Mat &output,
                                           double src_min,
                                           double src_max,
                                           double dst_min,
                                           double dst_max) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (input.channels() != 1) throw std::invalid_argument("Linear stretch requires single-channel image.");
    if (src_max <= src_min) throw std::invalid_argument("src_max must be greater than src_min.");
    if (dst_max <= dst_min) throw std::invalid_argument("dst_max must be greater than dst_min.");

    cv::Mat temp;
    input.convertTo(temp, CV_64F);
    double scale = (dst_max - dst_min) / (src_max - src_min);
    temp = (temp - src_min) * scale + dst_min;
    cv::min(temp, dst_max, temp);
    cv::max(temp, dst_min, temp);
    temp.convertTo(output, input.type());
}

void ImagePreprocessor::applyLinearStretchPercent(const cv::Mat &input,
                                                  cv::Mat &output,
                                                  double lower_percent,
                                                  double upper_percent,
                                                  double dst_min,
                                                  double dst_max) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (input.channels() != 1) throw std::invalid_argument("Linear stretch requires single-channel image.");
    if (lower_percent < 0.0 || upper_percent > 100.0 || lower_percent >= upper_percent) {
        throw std::invalid_argument("Percent values must satisfy 0 <= low < high <= 100.");
    }
    if (dst_max <= dst_min) throw std::invalid_argument("dst_max must be greater than dst_min.");

    cv::Mat src8 = input;
    if (input.type() != CV_8U) input.convertTo(src8, CV_8U);

    const int histSize = 256;
    int counts[histSize] = {0};
    const int total = src8.rows * src8.cols;
    for (int r = 0; r < src8.rows; ++r) {
        const uchar *row = src8.ptr<uchar>(r);
        for (int c = 0; c < src8.cols; ++c) counts[row[c]]++;
    }

    int lower_target = static_cast<int>(std::round(lower_percent / 100.0 * total));
    int upper_target = static_cast<int>(std::round(upper_percent / 100.0 * total));
    lower_target = std::clamp(lower_target, 0, total - 1);
    upper_target = std::clamp(upper_target, 0, total - 1);

    int cumulative = 0;
    int src_min = 0;
    for (int i = 0; i < histSize; ++i) {
        cumulative += counts[i];
        if (cumulative > lower_target) { src_min = i; break; }
    }

    cumulative = 0;
    int src_max = 255;
    for (int i = 0; i < histSize; ++i) {
        cumulative += counts[i];
        if (cumulative > upper_target) { src_max = i; break; }
    }
    if (src_max == src_min) src_max = std::min(255, src_min + 1);

    applyLinearStretch(src8, output, static_cast<double>(src_min), static_cast<double>(src_max),
                       dst_min, dst_max);
}

void ImagePreprocessor::applyLinearStretchColor(const cv::Mat &input,
                                                cv::Mat &output,
                                                double src_min,
                                                double src_max,
                                                double dst_min,
                                                double dst_max) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (input.channels() != 3) throw std::invalid_argument("Color linear stretch requires 3-channel image.");

    cv::Mat channels[3];
    cv::split(input, channels);
    for (int i = 0; i < 3; ++i) {
        applyLinearStretch(channels[i], channels[i], src_min, src_max, dst_min, dst_max);
    }
    cv::merge(channels, 3, output);
}

void ImagePreprocessor::applyLinearStretchColorPercent(const cv::Mat &input,
                                                       cv::Mat &output,
                                                       double lower_percent,
                                                       double upper_percent,
                                                       double dst_min,
                                                       double dst_max) const {
    if (input.empty()) throw std::invalid_argument("Input image is empty.");
    if (input.channels() != 3) throw std::invalid_argument("Color linear stretch requires 3-channel image.");

    cv::Mat channels[3];
    cv::split(input, channels);
    for (int i = 0; i < 3; ++i) {
        applyLinearStretchPercent(channels[i], channels[i], lower_percent, upper_percent, dst_min, dst_max);
    }
    cv::merge(channels, 3, output);
}

// ==================== ZebraDetector（替代你原来的 static + const_cast） ====================

static inline int countRisesInRowRange(const uchar* row_ptr, int x0, int x1) {
    int rises = 0;
    int prev = (row_ptr[x0] > 0) ? 1 : 0;
    for (int x = x0 + 1; x <= x1; ++x) {
        int cur = (row_ptr[x] > 0) ? 1 : 0;
        if (prev == 0 && cur == 1) ++rises;
        prev = cur;
    }
    return rises;
}

void ZebraDetector::reset() {
    locked_ = false;
    consec_hit_ = 0;
}

bool ZebraDetector::update(const cv::Mat& edges_cropped, cv::Mat* debug_draw) {
    if (locked_) return true;
    if (edges_cropped.empty() || edges_cropped.type() != CV_8UC1) {
        consec_hit_ = 0;
        return false;
    }

    int cs = std::clamp(p_.col_start, 0, edges_cropped.cols - 1);
    int ce = std::clamp(p_.col_end,   0, edges_cropped.cols - 1);
    int rs = std::clamp(p_.row_start, 0, edges_cropped.rows - 1);
    int re = std::clamp(p_.row_end,   0, edges_cropped.rows - 1);
    if (cs > ce) std::swap(cs, ce);
    if (rs > re) std::swap(rs, re);
    if (cs >= ce || rs >= re) {
        consec_hit_ = 0;
        return false;
    }

    // debug 画扫描框（不改原 edges_cropped）
    if (debug_draw) {
        cv::rectangle(*debug_draw,
                      cv::Rect(cs, rs, ce - cs + 1, re - rs + 1),
                      cv::Scalar(255), 1);
    }

    int hit_rows = 0;
    const int step = std::max(1, p_.row_step);

    for (int y = rs; y <= re; y += step) {
        const uchar* row = edges_cropped.ptr<uchar>(y);
        int rises = countRisesInRowRange(row, cs, ce);
        if (rises > p_.rises_thresh) {
            ++hit_rows;

            if (debug_draw) {
                // 命中行画白（画在 debug_draw 上）
                uchar* dbg_row = debug_draw->ptr<uchar>(y);
                for (int x = cs; x <= ce; ++x) dbg_row[x] = 255;
            }

            if (hit_rows >= p_.min_hit_rows) break;
        }
    }

    const bool frame_hit = (hit_rows >= p_.min_hit_rows);

    if (frame_hit) {
        ++consec_hit_;
        if (consec_hit_ >= std::max(1, p_.consecutive_frames)) {
            locked_ = true;
            return true;
        }
    } else {
        consec_hit_ = 0;
    }

    return false;
}
