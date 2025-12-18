#include <opencv2/opencv.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

// Simple worksheet replacement used to mirror the Python script's openpyxl usage.
struct Sheet {
    std::vector<std::vector<double>> data;

    void set(int row, int column, double value) {
        if (row <= 0 || column <= 0) {
            return;
        }
        if (static_cast<int>(data.size()) < row) {
            data.resize(row);
        }
        auto &line = data[row - 1];
        if (static_cast<int>(line.size()) < column) {
            line.resize(column, 0.0);
        }
        line[column - 1] = value;
    }
};

Sheet sheet_x;
Sheet sheet_y;

enum class State {
    left = 1,
    right = 2,
    center = 3,
    left_to_center = 4,
    right_to_center = 5
};

static double toSeconds(const std::chrono::steady_clock::time_point &tp) {
    return std::chrono::duration<double>(tp.time_since_epoch()).count();
}

static std::vector<double> linspace(double start, double end, int num) {
    std::vector<double> result;
    if (num <= 0) {
        return result;
    }
    if (num == 1) {
        result.push_back(start);
        return result;
    }
    double step = (end - start) / static_cast<double>(num - 1);
    result.reserve(num);
    for (int i = 0; i < num; ++i) {
        result.push_back(start + step * i);
    }
    return result;
}

static double mean_from_indices(const std::vector<int> &vec, const std::vector<int> &indices) {
    if (indices.empty()) {
        return 0.0;
    }
    double sum = 0.0;
    for (int idx : indices) {
        sum += vec[idx];
    }
    return sum / static_cast<double>(indices.size());
}

static cv::Vec2d linear_fit(const std::vector<int> &ys, const std::vector<int> &xs) {
    // Fits x = k * y + b
    const size_t n = xs.size();
    if (n == 0 || ys.size() != n) {
        return cv::Vec2d(0.0, 0.0);
    }
    double sum_y = 0.0;
    double sum_x = 0.0;
    double sum_yy = 0.0;
    double sum_xy = 0.0;
    for (size_t i = 0; i < n; ++i) {
        sum_y += ys[i];
        sum_x += xs[i];
        sum_yy += static_cast<double>(ys[i]) * ys[i];
        sum_xy += static_cast<double>(xs[i]) * ys[i];
    }
    double denom = static_cast<double>(n) * sum_yy - sum_y * sum_y;
    if (std::abs(denom) < 1e-9) {
        return cv::Vec2d(0.0, 0.0);
    }
    double k = (static_cast<double>(n) * sum_xy - sum_x * sum_y) / denom;
    double b = (sum_x - k * sum_y) / static_cast<double>(n);
    return cv::Vec2d(k, b);
}

class Bike {
public:
    // 车体主类：封装预处理、车道线检测、目标检测与状态管理
    Bike();

    // 图像预处理（降噪、透视、阈值、边缘、列加权）
    void img_preprocess();
    // 滑窗车道线提取与拟合
    void chuangkou();
    // Hough 线检测（备用）
    void img_HoughLines();
    // Hough 线结果过滤（备用）
    void img_HoughLines_filter();
    // 动态中心线平滑（备用）
    void img_dynamic_center_task();
    // 透视平面到原图坐标求解
    std::vector<double> solve_linear_equations(double x_warp, double y_warp) const;
    // 点到线距离
    double distance_to_line(const std::pair<cv::Point2d, cv::Point2d> &lanes,
                            const cv::Point2d &point) const;
    // 锥桶检测
    void zhuitong_test();
    // 斑马线检测
    void find_zebra_crossing();
    // 颜色过滤（蓝/白）
    void keep_blue_and_white();
    // 蓝色矩形检测（变道标识）
    void detect_blue_rectangle();
    // 启停指令打印
    void send_start_command();
    void send_stop_command();
    // 状态切换
    void state_change();
    // 循迹控制占位
    void xunji();

    cv::Mat img;
    cv::Mat warp_img;
    cv::Mat warp_img_show;
    cv::Mat warp_img_biandao;
    cv::Mat edges;
    int frame_count;
    std::string biandao_flag;
    int banma_stop_flag;
    int banma_start_flag;
    int zhui_count;
    std::string zhui_flag;
    bool banma_confirmed;
    double cputime_seconds;

private:
    void get_warp_M();
    double gaosi_stimulate(double x) const;

    cv::Mat M;
    cv::Mat M_inverse;
    cv::Size img_size;
    double alpha;
    State state;
    std::vector<int> line_points_x;
    std::vector<int> left_line_x;
    std::vector<int> right_line_x;
    std::vector<int> rightx_mean_list;
    std::vector<int> leftx_mean_list;
    int leftx_mean;
    int rightx_mean;
    cv::Vec2d left_fit;
    cv::Vec2d right_fit;
    cv::Vec2d left_fit_average;
    cv::Vec2d right_fit_average;
    int y;
    int error_flag;
    double to_center_x;
    double find_current_x_delta_x;
    std::vector<cv::Vec2d> left_fit_history;
    std::vector<cv::Vec2d> right_fit_history;
    std::vector<double> leftlane_x;
    std::vector<double> rightlane_x;
    std::vector<double> leftcenter_x;
    std::vector<double> rightcenter_x;
    std::vector<double> centerlane_x;
    int left_undetect_error;
    int right_undetect_error;
    int count;
    int zhuileft_count;
    int zhuiright_count;
    int window0_left_meanx;
    int window0_right_meanx;
    int window1_left_meanx;
    int window1_right_meanx;
    double window1_beta;
    int window1_left_meanx_past;
    int window1_right_meanx_past;
    int zhui_delay_count;
    int banma_flag_counter;
    int banma_count;
    int biandao_count;
    int picture_window_width;
    int picture_window_interval;
    int white_threshold;
    int dynamic_center_x;
};

// 初始化所有成员，设置透视矩阵与默认状态
// 构造并初始化默认参数与状态
Bike::Bike() {
    get_warp_M();
    img_size = cv::Size(640, 480);
    alpha = 0.0008;
    state = State::center;
    leftx_mean = 220;
    rightx_mean = 415;
    y = 480;
    error_flag = 0;
    to_center_x = 50;
    find_current_x_delta_x = 70;
    left_undetect_error = 0;
    right_undetect_error = 0;
    count = 0;
    zhuileft_count = 0;
    zhuiright_count = 0;
    zhui_flag = "";
    zhui_count = 0;
    window0_left_meanx = 220;
    window0_right_meanx = 415;
    window1_left_meanx = 220;
    window1_right_meanx = 415;
    window1_beta = 0.1;
    window1_left_meanx_past = -1;
    window1_right_meanx_past = -1;
    zhui_delay_count = 0;
    banma_flag_counter = 0;
    banma_confirmed = false;
    banma_count = 0;
    biandao_flag = "0";
    biandao_count = 0;
    cputime_seconds = 0.0;
    banma_stop_flag = 0;
    banma_start_flag = 0;
    picture_window_width = 25;
    picture_window_interval = 20;
    frame_count = 0;
    white_threshold = 255;
    dynamic_center_x = 320;
}

// 计算鸟瞰透视变换矩阵及逆矩阵
void Bike::get_warp_M() {
    double objdx = 200;
    double objdy = 230;
    double imgdx = 220;
    double imgdy = 250;
    std::vector<cv::Point2f> pts1{{172.0F, 330.0F}, {461.0F, 330.0F}, {75.0F, 475.0F}, {546.0F, 475.0F}};
    std::vector<cv::Point2f> pts2{{static_cast<float>(imgdx), static_cast<float>(imgdy)},
                                  {static_cast<float>(imgdx + objdx), static_cast<float>(imgdy)},
                                  {static_cast<float>(imgdx), static_cast<float>(imgdy + objdy)},
                                  {static_cast<float>(imgdx + objdx), static_cast<float>(imgdy + objdy)}};
    M = cv::getPerspectiveTransform(pts1, pts2);
    M_inverse = cv::getPerspectiveTransform(pts2, pts1);
}

// 列权重高斯函数，根据当前状态/变道场景选择单峰或双峰分布
double Bike::gaosi_stimulate(double x) const {
    double column_sum_variance = 200.0 / 0.69314718055995;  // 200 / ln2
    double y_val = 0.0;
    if (biandao_flag == "0" || biandao_flag == "finish" || biandao_flag == "left_finish" ||
        biandao_flag == "right_finish") {
        if (state == State::center) {
            double u1 = 220.0;
            double u2 = 415.0;
            y_val = std::exp(-(x - u1) * (x - u1) / (2 * column_sum_variance)) +
                    std::exp(-(x - u2) * (x - u2) / (2 * column_sum_variance));
        } else if (state == State::left_to_center) {
            double u1 = static_cast<double>(window0_left_meanx);
            y_val = std::exp(-(x - u1) * (x - u1) / (2 * column_sum_variance));
        } else if (state == State::right_to_center) {
            double u2 = static_cast<double>(window0_right_meanx);
            y_val = std::exp(-(x - u2) * (x - u2) / (2 * column_sum_variance));
        }
    } else if (biandao_flag == "left") {
        double u2 = (biandao_count == 0) ? window0_left_meanx : window0_right_meanx;
        double u1 = u2 - 195;
        y_val = std::exp(-(x - u1) * (x - u1) / (2 * column_sum_variance)) +
                std::exp(-(x - u2) * (x - u2) / (2 * column_sum_variance));
    } else if (biandao_flag == "right") {
        double u1 = (biandao_count == 0) ? window0_right_meanx : window0_left_meanx;
        double u2 = u1 + 195;
        y_val = std::exp(-(x - u1) * (x - u1) / (2 * column_sum_variance)) +
                std::exp(-(x - u2) * (x - u2) / (2 * column_sum_variance));
    }
    return y_val;
}

// 图像预处理：降噪、透视、阈值自适应、边缘提取、列权重极值搜索
void Bike::img_preprocess() {
    cv::Mat blurred;
    cv::medianBlur(img, blurred, 5);
    cv::Mat bilateral;
    cv::bilateralFilter(blurred, bilateral, 5, 75, 75);  // OpenCV bilateral requires different src/dst
    blurred = bilateral;
    cv::warpPerspective(blurred, warp_img_show, M, img_size);
    cv::warpPerspective(blurred, warp_img_biandao, M, img_size);

    cv::Mat gray;
    cv::cvtColor(blurred, gray, cv::COLOR_BGR2GRAY);
    cv::warpPerspective(gray, warp_img, M, img_size);

    cv::Mat thresholded;
    // 自适应降低二值阈值，保证白色面积足够
    while (true) {
        cv::threshold(warp_img, thresholded, white_threshold, 255, cv::THRESH_BINARY);
        double sum_val = cv::sum(thresholded)[0];
        if (sum_val > 1'500'000.0) {
            break;
        }
        white_threshold -= 5;
        if (white_threshold < 0) {
            white_threshold = 0;
            break;
        }
    }
    std::cout << "threshold=" << white_threshold << std::endl;

    cv::Mat edges_local;
    // 边缘检测 + 膨胀 + 闭运算，再套梯形掩膜限定 ROI
    cv::Canny(thresholded, edges_local, 50, 150);
    cv::Mat kernel = cv::Mat::ones(4, 4, CV_8U);
    cv::dilate(edges_local, edges_local, kernel, cv::Point(-1, -1), 2);
    cv::Mat kernel_rect = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(4, 4));
    cv::morphologyEx(edges_local, edges_local, cv::MORPH_CLOSE, kernel_rect);

    cv::Mat edges_mask = cv::Mat::zeros(img_size.height, img_size.width, CV_8U);
    std::vector<cv::Point> pts{{10, 0}, {630, 0}, {455, img_size.height}, {190, img_size.height}};
    std::vector<std::vector<cv::Point>> pts_vec{pts};
    cv::fillPoly(edges_mask, pts_vec, cv::Scalar(255));
    cv::imshow("mask_tixing", edges_mask);
    cv::bitwise_and(edges_local, edges_local, edges, edges_mask);

    if (frame_count % 2 == 0) {
        // 每隔一帧做列求和 + 平滑 + 高斯权重，写入 sheet_x
        std::vector<double> column_sum(img_size.width, 0.0);
        for (int row = 0; row < edges.rows; ++row) {
            const uchar *ptr = edges.ptr<uchar>(row);
            for (int col = 0; col < edges.cols; ++col) {
                column_sum[col] += ptr[col];
            }
        }

        int half = (picture_window_width - 1) / 2;
        std::vector<double> column_sum_average(img_size.width, 0.0);
        for (int x = 0; x < img_size.width; ++x) {
            int left = std::max(0, x - half);
            int right = std::min(img_size.width - 1, x + half);
            double sum = 0.0;
            int count_pixels = 0;
            for (int idx = left; idx <= right; ++idx) {
                sum += column_sum[idx];
                ++count_pixels;
            }
            double avg = (count_pixels > 0) ? (sum / static_cast<double>(count_pixels)) : 0.0;
            column_sum_average[x] = avg * gaosi_stimulate(static_cast<double>(x + 1));
        }

        double max_val = *std::max_element(column_sum_average.begin(), column_sum_average.end());
        std::cout << max_val << std::endl;
        if (max_val > 0.0) {
            for (double &v : column_sum_average) {
                v /= max_val;
            }
        }

        for (size_t j = 0; j < column_sum_average.size(); ++j) {
            sheet_x.set(frame_count, static_cast<int>(j) + 1, column_sum_average[j]);
        }

        // 寻找局部极大值作为左右车道初始种子
        std::vector<std::pair<int, double>> local_maxima;
        for (int i = 1; i < static_cast<int>(column_sum_average.size()) - 1; ++i) {
            for (int j = 1; j < 100; j += 2) {
                int left_idx = i - j;
                int right_idx = i + j;
                if (left_idx < 0 || right_idx >= static_cast<int>(column_sum_average.size())) {
                    break;
                }
                if (column_sum_average[i] > column_sum_average[i - 1] &&
                    column_sum_average[i] > column_sum_average[i + 1] &&
                    column_sum_average[i] - column_sum_average[left_idx] > 0.05 &&
                    column_sum_average[i] - column_sum_average[right_idx] > 0.05) {
                    local_maxima.emplace_back(i, column_sum_average[i]);
                    break;
                }
            }

            if (biandao_flag == "0" || biandao_flag == "finish" || biandao_flag == "left_finish" ||
                biandao_flag == "right_finish") {
                if (state == State::center) {
                    if (local_maxima.size() == 2) {
                        if (local_maxima[1].first - local_maxima[0].first > 150) {
                            window0_left_meanx = local_maxima[0].first;
                            window0_right_meanx = local_maxima[1].first;
                            for (size_t idx = 0; idx < local_maxima.size(); ++idx) {
                                sheet_y.set(frame_count, static_cast<int>(idx) + 1,
                                            local_maxima[idx].first / 640.0);
                            }
                            break;
                        } else {
                            local_maxima.pop_back();
                            continue;
                        }
                    }
                } else if (state == State::left_to_center) {
                    if (local_maxima.size() == 1) {
                        window0_left_meanx = local_maxima[0].first;
                        break;
                    }
                } else if (state == State::right_to_center) {
                    if (local_maxima.size() == 1) {
                        window0_right_meanx = local_maxima[0].first;
                        break;
                    }
                }
            } else if (biandao_flag == "left") {
                if (biandao_count == 0) {
                    if (local_maxima.size() == 1 && local_maxima[0].first < 320) {
                        window0_right_meanx = local_maxima[0].first;
                    }
                } else {
                    if (local_maxima.size() == 1) {
                        if (std::abs(local_maxima[0].first - window0_right_meanx) < 20) {
                            window0_right_meanx = local_maxima[0].first;
                        } else if (window0_right_meanx - local_maxima[0].first > 140) {
                            window0_left_meanx = local_maxima[0].first;
                            continue;
                        }
                    } else if (local_maxima.size() == 2) {
                        if (local_maxima[1].first - local_maxima[0].first > 140) {
                            window0_right_meanx = local_maxima[1].first;
                            window0_left_meanx = local_maxima[0].first;
                            break;
                        } else {
                            local_maxima.pop_back();
                            continue;
                        }
                    }
                }
            } else if (biandao_flag == "right") {
                if (local_maxima.size() == 1) {
                    window0_left_meanx = local_maxima[0].first;
                    window0_right_meanx = window0_left_meanx + 195;
                    break;
                }
            }
        }

        std::cout << "local_maxima: [";
        for (size_t idx = 0; idx < local_maxima.size(); ++idx) {
            std::cout << "(" << local_maxima[idx].first << "," << local_maxima[idx].second << ")";
            if (idx + 1 < local_maxima.size()) {
                std::cout << ", ";
            }
        }
        std::cout << "]" << std::endl;
    }
}

// 滑窗搜索车道线，逐层跟踪并拟合左右线与中线
void Bike::chuangkou() {
    const int margin = 35;
    const int minpix = 25;
    std::vector<std::vector<int>> left_lane_inds;
    std::vector<std::vector<int>> right_lane_inds;
    int last_good_left_inds_len = 0;
    int last_good_right_inds_len = 0;
    const int nwindows = 8;
    const int window_height = static_cast<int>(img_size.height / nwindows);

    std::vector<int> nonzerox;
    std::vector<int> nonzeroy;
    nonzerox.reserve(edges.rows * edges.cols / 4);
    nonzeroy.reserve(edges.rows * edges.cols / 4);
    for (int row = 0; row < edges.rows; ++row) {
        const uchar *ptr = edges.ptr<uchar>(row);
        for (int col = 0; col < edges.cols; ++col) {
            if (ptr[col] != 0) {
                nonzeroy.push_back(row);
                nonzerox.push_back(col);
            }
        }
    }

    auto gather_indices = [&](int win_x_low, int win_x_high, int win_y_low, int win_y_high) {
        std::vector<int> indices;
        for (size_t idx = 0; idx < nonzerox.size(); ++idx) {
            if (nonzeroy[idx] >= win_y_low && nonzeroy[idx] < win_y_high && nonzerox[idx] >= win_x_low &&
                nonzerox[idx] < win_x_high) {
                indices.push_back(static_cast<int>(idx));
            }
        }
        return indices;
    };

    leftx_mean = 220;
    rightx_mean = 415;

    for (int window = 0; window < nwindows; ++window) {
        int win_y_low = img_size.height - (window + 1) * window_height;
        int win_y_high = img_size.height - window * window_height;
        if (biandao_flag == "0" || biandao_flag == "finish" || biandao_flag == "left_finish" ||
            biandao_flag == "right_finish") {
            if (window == 0) {
                if (state == State::left || state == State::center || state == State::left_to_center) {
                    int win_xleft_low = window0_left_meanx - margin;
                    int win_xleft_high = window0_left_meanx + margin;
                    auto good_left_inds = gather_indices(win_xleft_low, win_xleft_high, win_y_low, win_y_high);
                    left_lane_inds.push_back(good_left_inds);
                    last_good_left_inds_len = static_cast<int>(good_left_inds.size());
                    if (last_good_left_inds_len > minpix) {
                        cv::rectangle(warp_img_show, cv::Point(win_xleft_low, win_y_low),
                                      cv::Point(win_xleft_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                        double mean_val = mean_from_indices(nonzerox, good_left_inds);
                        if (mean_val - window0_left_meanx > 5) {
                            window0_left_meanx += 10;
                        } else if (mean_val - window0_left_meanx < -5) {
                            window0_left_meanx -= 10;
                        }
                    } else {
                        left_undetect_error = 1;
                    }
                    leftx_mean = window0_left_meanx;
                    if (count == 0) {
                        window1_left_meanx_past = window0_left_meanx;
                    }
                }

                if (state == State::right || state == State::center || state == State::right_to_center) {
                    int win_xright_low = window0_right_meanx - margin;
                    int win_xright_high = window0_right_meanx + margin;
                    auto good_right_inds = gather_indices(win_xright_low, win_xright_high, win_y_low, win_y_high);
                    right_lane_inds.push_back(good_right_inds);
                    last_good_right_inds_len = static_cast<int>(good_right_inds.size());
                    if (last_good_right_inds_len > minpix) {
                        cv::rectangle(warp_img_show, cv::Point(win_xright_low, win_y_low),
                                      cv::Point(win_xright_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                        double mean_val = mean_from_indices(nonzerox, good_right_inds);
                        if (mean_val - window0_right_meanx > 5) {
                            window0_right_meanx += 10;
                        } else if (mean_val - window0_right_meanx < -5) {
                            window0_right_meanx -= 10;
                        }
                    } else {
                        right_undetect_error = 1;
                    }
                    rightx_mean = window0_right_meanx;
                    if (count == 0) {
                        window1_right_meanx_past = window0_right_meanx;
                    }
                }
            } else if (window == 1) {
                if (state == State::left || state == State::center || state == State::left_to_center) {
                    if (left_undetect_error == 1 && window1_left_meanx_past >= 0) {
                        window1_left_meanx =
                            static_cast<int>((1 - window1_beta) * window1_left_meanx_past +
                                             window1_beta * window0_left_meanx);
                    } else {
                        window1_left_meanx = window0_left_meanx;
                    }
                    int win_xleft_low = window1_left_meanx - margin;
                    int win_xleft_high = window1_left_meanx + margin;
                    auto good_left_inds = gather_indices(win_xleft_low, win_xleft_high, win_y_low, win_y_high);
                    left_lane_inds.push_back(good_left_inds);
                    last_good_left_inds_len = static_cast<int>(good_left_inds.size());
                    if (last_good_left_inds_len > minpix) {
                        cv::rectangle(warp_img_show, cv::Point(win_xleft_low, win_y_low),
                                      cv::Point(win_xleft_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                        if (left_undetect_error == 1) {
                            left_undetect_error = 0;
                        }
                        double mean_val = mean_from_indices(nonzerox, good_left_inds);
                        if (mean_val - window1_left_meanx > 5) {
                            window1_left_meanx += 10;
                        } else if (mean_val - window1_left_meanx < -5) {
                            window1_left_meanx -= 10;
                        }
                    }
                    leftx_mean = window1_left_meanx;
                }

                if (state == State::right || state == State::center || state == State::right_to_center) {
                    if (right_undetect_error == 1 && window1_right_meanx_past >= 0) {
                        window1_right_meanx =
                            static_cast<int>((1 - window1_beta) * window1_right_meanx_past +
                                             window1_beta * window0_right_meanx);
                    } else {
                        window1_right_meanx = window0_right_meanx;
                    }
                    int win_xright_low = window1_right_meanx - margin;
                    int win_xright_high = window1_right_meanx + margin;
                    auto good_right_inds = gather_indices(win_xright_low, win_xright_high, win_y_low, win_y_high);
                    right_lane_inds.push_back(good_right_inds);
                    last_good_right_inds_len = static_cast<int>(good_right_inds.size());
                    if (last_good_right_inds_len > minpix) {
                        cv::rectangle(warp_img_show, cv::Point(win_xright_low, win_y_low),
                                      cv::Point(win_xright_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                        if (right_undetect_error == 1) {
                            right_undetect_error = 0;
                        }
                        double mean_val = mean_from_indices(nonzerox, good_right_inds);
                        if (mean_val - window1_right_meanx > 5) {
                            window1_right_meanx += 10;
                        } else if (mean_val - window1_right_meanx < -5) {
                            window1_right_meanx -= 10;
                        }
                    }
                    rightx_mean = window1_right_meanx;
                }
            } else {
                if (state == State::left || state == State::center || state == State::left_to_center) {
                    int win_xleft_low = leftx_mean - margin;
                    int win_xleft_high = leftx_mean + margin;
                    cv::rectangle(warp_img_show, cv::Point(win_xleft_low, win_y_low),
                                  cv::Point(win_xleft_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                    auto good_left_inds = gather_indices(win_xleft_low, win_xleft_high, win_y_low, win_y_high);
                    left_lane_inds.push_back(good_left_inds);
                    last_good_left_inds_len = static_cast<int>(good_left_inds.size());
                }

                if (state == State::right || state == State::center || state == State::right_to_center) {
                    int win_xright_low = rightx_mean - margin;
                    int win_xright_high = rightx_mean + margin;
                    cv::rectangle(warp_img_show, cv::Point(win_xright_low, win_y_low),
                                  cv::Point(win_xright_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                    auto good_right_inds = gather_indices(win_xright_low, win_xright_high, win_y_low, win_y_high);
                    right_lane_inds.push_back(good_right_inds);
                    last_good_right_inds_len = static_cast<int>(good_right_inds.size());
                }

                if (state == State::left || state == State::center || state == State::left_to_center) {
                    if (last_good_left_inds_len > minpix) {
                        double mean_val = mean_from_indices(nonzerox, left_lane_inds.back());
                        leftx_mean = static_cast<int>(std::lround(mean_val));
                    }
                }

                if (state == State::right || state == State::center || state == State::right_to_center) {
                    if (last_good_right_inds_len > minpix) {
                        double mean_val = mean_from_indices(nonzerox, right_lane_inds.back());
                        rightx_mean = static_cast<int>(std::lround(mean_val));
                    }
                }
            }
        } else if (biandao_flag == "left") {
            if (biandao_count == 0) {
                window1_right_meanx_past = window1_left_meanx_past;
                window1_right_meanx = window1_left_meanx;
                rightx_mean = leftx_mean;
                right_fit_history = left_fit_history;
                biandao_count = 1;
            }
            if (window == 0) {
                int win_xright_low = window0_right_meanx - margin;
                int win_xright_high = window0_right_meanx + margin;
                auto good_right_inds = gather_indices(win_xright_low, win_xright_high, win_y_low, win_y_high);
                right_lane_inds.push_back(good_right_inds);
                last_good_right_inds_len = static_cast<int>(good_right_inds.size());
                if (last_good_right_inds_len > minpix) {
                    cv::rectangle(warp_img_show, cv::Point(win_xright_low, win_y_low),
                                  cv::Point(win_xright_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                    double mean_val = mean_from_indices(nonzerox, good_right_inds);
                    if (mean_val - window0_right_meanx > 5) {
                        window0_right_meanx += 10;
                    } else if (mean_val - window0_right_meanx < -5) {
                        window0_right_meanx -= 10;
                    }
                } else {
                    right_undetect_error = 1;
                }
                rightx_mean = window0_right_meanx;
            } else {
                int win_xright_low = rightx_mean - margin;
                int win_xright_high = rightx_mean + margin;
                cv::rectangle(warp_img_show, cv::Point(win_xright_low, win_y_low),
                              cv::Point(win_xright_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                auto good_right_inds = gather_indices(win_xright_low, win_xright_high, win_y_low, win_y_high);
                right_lane_inds.push_back(good_right_inds);
                last_good_right_inds_len = static_cast<int>(good_right_inds.size());
                if (last_good_right_inds_len > minpix) {
                    double mean_val = mean_from_indices(nonzerox, good_right_inds);
                    rightx_mean = static_cast<int>(std::lround(mean_val));
                }
            }
        } else if (biandao_flag == "right") {
            if (biandao_count == 0) {
                window1_left_meanx = window1_right_meanx;
                leftx_mean = rightx_mean;
                left_fit_history = right_fit_history;
                biandao_count = 1;
            }
            if (window == 0) {
                int win_xleft_low = window0_left_meanx - margin;
                int win_xleft_high = window0_left_meanx + margin;
                auto good_left_inds = gather_indices(win_xleft_low, win_xleft_high, win_y_low, win_y_high);
                left_lane_inds.push_back(good_left_inds);
                last_good_left_inds_len = static_cast<int>(good_left_inds.size());
                if (last_good_left_inds_len > minpix) {
                    cv::rectangle(warp_img_show, cv::Point(win_xleft_low, win_y_low),
                                  cv::Point(win_xleft_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                    double mean_val = mean_from_indices(nonzerox, good_left_inds);
                    if (mean_val - window0_left_meanx > 5) {
                        window0_left_meanx += 10;
                    } else if (mean_val - window0_left_meanx < -5) {
                        window0_left_meanx -= 10;
                    }
                } else {
                    left_undetect_error = 1;
                }
                leftx_mean = window0_left_meanx;
            } else {
                int win_xleft_low = leftx_mean - margin;
                int win_xleft_high = leftx_mean + margin;
                cv::rectangle(warp_img_show, cv::Point(win_xleft_low, win_y_low),
                              cv::Point(win_xleft_high, win_y_high), cv::Scalar(0, 255, 0), 2);
                auto good_left_inds = gather_indices(win_xleft_low, win_xleft_high, win_y_low, win_y_high);
                left_lane_inds.push_back(good_left_inds);
                last_good_left_inds_len = static_cast<int>(good_left_inds.size());
                if (last_good_left_inds_len > minpix) {
                    double mean_val = mean_from_indices(nonzerox, good_left_inds);
                    leftx_mean = static_cast<int>(std::lround(mean_val));
                }
            }
        }
    }

    auto flatten_indices = [](const std::vector<std::vector<int>> &src) {
        std::vector<int> flat;
        size_t total = 0;
        for (const auto &v : src) {
            total += v.size();
        }
        flat.reserve(total);
        for (const auto &v : src) {
            flat.insert(flat.end(), v.begin(), v.end());
        }
        return flat;
    };

    if (biandao_flag == "0" || biandao_flag == "finish" || biandao_flag == "left_finish" ||
        biandao_flag == "right_finish") {
        if (state == State::left || state == State::center || state == State::left_to_center) {
            auto left_inds = flatten_indices(left_lane_inds);
            if (!left_inds.empty()) {
                std::vector<int> leftx;
                std::vector<int> lefty;
                leftx.reserve(left_inds.size());
                lefty.reserve(left_inds.size());
                for (int idx : left_inds) {
                    leftx.push_back(nonzerox[idx]);
                    lefty.push_back(nonzeroy[idx]);
                }
                if (!leftx.empty() && !lefty.empty()) {
                    left_fit = linear_fit(lefty, leftx);
                    if (count == 0 || biandao_flag == "left_finish") {
                        left_fit_history.assign(15, left_fit);
                    } else {
                        if (left_fit_history.size() != 15) {
                            left_fit_history.assign(15, left_fit);
                        } else {
                            for (int i = static_cast<int>(left_fit_history.size()) - 1; i > 0; --i) {
                                left_fit_history[i] = left_fit_history[i - 1];
                            }
                            left_fit_history[0] = left_fit;
                        }
                    }
                    double left_k = 0.0;
                    double left_b = 0.0;
                    if (!left_fit_history.empty()) {
                        for (const auto &val : left_fit_history) {
                            left_k += val[0];
                            left_b += val[1];
                        }
                        left_k /= static_cast<double>(left_fit_history.size());
                        left_b /= static_cast<double>(left_fit_history.size());
                    }
                    left_fit_average = cv::Vec2d(left_k, left_b);

                    leftlane_x.clear();
                    auto y_vals = linspace(0, 480, 15);
                    for (double yv : y_vals) {
                        leftlane_x.push_back(left_fit_average[0] * yv + left_fit_average[1]);
                    }
                    std::vector<cv::Point> points;
                    for (size_t i = 0; i < y_vals.size(); ++i) {
                        points.emplace_back(static_cast<int>(leftlane_x[i]), static_cast<int>(y_vals[i]));
                    }
                    cv::polylines(warp_img_show, points, false, cv::Scalar(255, 0, 0), 2);
                }
            }
        }

        if (state == State::right || state == State::center || state == State::right_to_center) {
            auto right_inds = flatten_indices(right_lane_inds);
            if (!right_inds.empty()) {
                std::vector<int> rightx;
                std::vector<int> righty;
                rightx.reserve(right_inds.size());
                righty.reserve(right_inds.size());
                for (int idx : right_inds) {
                    rightx.push_back(nonzerox[idx]);
                    righty.push_back(nonzeroy[idx]);
                }
                if (!rightx.empty() && !righty.empty()) {
                    right_fit = linear_fit(righty, rightx);
                    if (count == 0 || biandao_flag == "right_finish") {
                        right_fit_history.assign(15, right_fit);
                    } else {
                        if (right_fit_history.size() != 15) {
                            right_fit_history.assign(15, right_fit);
                        } else {
                            for (int i = static_cast<int>(right_fit_history.size()) - 1; i > 0; --i) {
                                right_fit_history[i] = right_fit_history[i - 1];
                            }
                            right_fit_history[0] = right_fit;
                        }
                    }
                    double right_k = 0.0;
                    double right_b = 0.0;
                    if (!right_fit_history.empty()) {
                        for (const auto &val : right_fit_history) {
                            right_k += val[0];
                            right_b += val[1];
                        }
                        right_k /= static_cast<double>(right_fit_history.size());
                        right_b /= static_cast<double>(right_fit_history.size());
                    }
                    right_fit_average = cv::Vec2d(right_k, right_b);

                    rightlane_x.clear();
                    auto y_vals = linspace(0, 480, 15);
                    for (double yv : y_vals) {
                        rightlane_x.push_back(right_fit_average[0] * yv + right_fit_average[1]);
                    }
                    std::vector<cv::Point> points;
                    for (size_t i = 0; i < y_vals.size(); ++i) {
                        points.emplace_back(static_cast<int>(rightlane_x[i]), static_cast<int>(y_vals[i]));
                    }
                    cv::polylines(warp_img_show, points, false, cv::Scalar(255, 0, 0), 2);
                }
            }
        }

        if (biandao_flag == "left_finish" || biandao_flag == "right_finish") {
            biandao_flag = "finish";
        }

        if (state == State::center || state == State::left_to_center || state == State::right_to_center) {
            centerlane_x.clear();
            if (state == State::center) {
                if (left_undetect_error == 0 && right_undetect_error == 0) {
                    for (size_t i = 0; i < 15; ++i) {
                        centerlane_x.push_back((leftlane_x[i] + rightlane_x[i]) / 2.0);
                    }
                } else if (right_undetect_error == 1) {
                    for (size_t i = 0; i < 15; ++i) {
                        centerlane_x.push_back(leftlane_x[i] + 90);
                    }
                } else if (left_undetect_error == 1) {
                    for (size_t i = 0; i < 15; ++i) {
                        centerlane_x.push_back(rightlane_x[i] - 90);
                    }
                }
                auto y_vals = linspace(0, 480, 15);
                std::vector<cv::Point> points;
                for (size_t i = 0; i < y_vals.size(); ++i) {
                    points.emplace_back(static_cast<int>(centerlane_x[i]), static_cast<int>(y_vals[i]));
                }
                cv::polylines(warp_img_show, points, false, cv::Scalar(255, 255, 0), 2);
            }
        }

        if (state == State::center || state == State::left_to_center || state == State::left) {
            leftcenter_x.clear();
            auto y_vals = linspace(0, 480, 15);
            if (state == State::center) {
                for (size_t i = 0; i < 15; ++i) {
                    leftcenter_x.push_back((leftlane_x[i] + centerlane_x[i]) / 2.0);
                }
            } else if (state == State::left_to_center) {
                for (size_t i = 0; i < 15; ++i) {
                    leftcenter_x.push_back(leftlane_x[i] + 45);
                }
            }
            std::vector<cv::Point> points;
            for (size_t i = 0; i < y_vals.size(); ++i) {
                points.emplace_back(static_cast<int>(leftcenter_x[i]), static_cast<int>(y_vals[i]));
            }
            cv::polylines(warp_img_show, points, false, cv::Scalar(0, 255, 255), 2);
        }

        if (state == State::center || state == State::right_to_center || state == State::right) {
            rightcenter_x.clear();
            auto y_vals = linspace(0, 480, 15);
            if (state == State::center) {
                for (size_t i = 0; i < 15; ++i) {
                    rightcenter_x.push_back((rightlane_x[i] + centerlane_x[i]) / 2.0);
                }
            } else if (state == State::right_to_center) {
                for (size_t i = 0; i < 15; ++i) {
                    rightcenter_x.push_back(rightlane_x[i] - 45);
                }
            }
            std::vector<cv::Point> points;
            for (size_t i = 0; i < y_vals.size(); ++i) {
                points.emplace_back(static_cast<int>(rightcenter_x[i]), static_cast<int>(y_vals[i]));
            }
            cv::polylines(warp_img_show, points, false, cv::Scalar(0, 255, 255), 2);
        }
    } else if (biandao_flag == "left") {
        auto right_inds = flatten_indices(right_lane_inds);
        if (!right_inds.empty()) {
            std::vector<int> rightx;
            std::vector<int> righty;
            rightx.reserve(right_inds.size());
            righty.reserve(right_inds.size());
            for (int idx : right_inds) {
                rightx.push_back(nonzerox[idx]);
                righty.push_back(nonzeroy[idx]);
            }
            if (!rightx.empty() && !righty.empty()) {
                right_fit = linear_fit(righty, rightx);
                if (count == 0) {
                    right_fit_history.assign(15, right_fit);
                } else {
                    if (right_fit_history.size() != 15) {
                        right_fit_history.assign(15, right_fit);
                    } else {
                        for (int i = static_cast<int>(right_fit_history.size()) - 1; i > 0; --i) {
                            right_fit_history[i] = right_fit_history[i - 1];
                        }
                        right_fit_history[0] = right_fit;
                    }
                }
                double right_k = 0.0;
                double right_b = 0.0;
                for (const auto &val : right_fit_history) {
                    right_k += val[0];
                    right_b += val[1];
                }
                right_k /= static_cast<double>(right_fit_history.size());
                right_b /= static_cast<double>(right_fit_history.size());
                right_fit_average = cv::Vec2d(right_k, right_b);

                rightlane_x.clear();
                auto y_vals = linspace(0, 480, 15);
                for (double yv : y_vals) {
                    rightlane_x.push_back(right_fit_average[0] * yv + right_fit_average[1]);
                }
                std::vector<cv::Point> points;
                for (size_t i = 0; i < y_vals.size(); ++i) {
                    points.emplace_back(static_cast<int>(rightlane_x[i]), static_cast<int>(y_vals[i]));
                }
                cv::polylines(warp_img_show, points, false, cv::Scalar(255, 0, 0), 2);
            }
        }
        centerlane_x.clear();
        for (size_t i = 0; i < 15; ++i) {
            centerlane_x.push_back(rightlane_x[i] - 90);
        }
        auto y_vals = linspace(0, 480, 15);
        std::vector<cv::Point> points;
        for (size_t i = 0; i < y_vals.size(); ++i) {
            points.emplace_back(static_cast<int>(centerlane_x[i]), static_cast<int>(y_vals[i]));
        }
        cv::polylines(warp_img_show, points, false, cv::Scalar(255, 255, 0), 2);

        if (window0_right_meanx > 415 - margin - 5) {
            biandao_flag = "left_finish";
            left_fit_history.clear();
        }
    } else if (biandao_flag == "right") {
        auto left_inds = flatten_indices(left_lane_inds);
        if (!left_inds.empty()) {
            std::vector<int> leftx;
            std::vector<int> lefty;
            leftx.reserve(left_inds.size());
            lefty.reserve(left_inds.size());
            for (int idx : left_inds) {
                leftx.push_back(nonzerox[idx]);
                lefty.push_back(nonzeroy[idx]);
            }
            if (!leftx.empty() && !lefty.empty()) {
                left_fit = linear_fit(lefty, leftx);
                if (count == 0) {
                    left_fit_history.assign(15, left_fit);
                } else {
                    if (left_fit_history.size() != 15) {
                        left_fit_history.assign(15, left_fit);
                    } else {
                        for (int i = static_cast<int>(left_fit_history.size()) - 1; i > 0; --i) {
                            left_fit_history[i] = left_fit_history[i - 1];
                        }
                        left_fit_history[0] = left_fit;
                    }
                }
                double left_k = 0.0;
                double left_b = 0.0;
                for (const auto &val : left_fit_history) {
                    left_k += val[0];
                    left_b += val[1];
                }
                left_k /= static_cast<double>(left_fit_history.size());
                left_b /= static_cast<double>(left_fit_history.size());
                left_fit_average = cv::Vec2d(left_k, left_b);

                leftlane_x.clear();
                auto y_vals = linspace(0, 480, 15);
                for (double yv : y_vals) {
                    leftlane_x.push_back(left_fit_average[0] * yv + left_fit_average[1]);
                }
                std::vector<cv::Point> points;
                for (size_t i = 0; i < y_vals.size(); ++i) {
                    points.emplace_back(static_cast<int>(leftlane_x[i]), static_cast<int>(y_vals[i]));
                }
                cv::polylines(warp_img_show, points, false, cv::Scalar(255, 0, 0), 2);
            }
        }
        centerlane_x.clear();
        for (size_t i = 0; i < 15; ++i) {
            centerlane_x.push_back(leftlane_x[i] + 90);
        }
        auto y_vals = linspace(0, 480, 15);
        std::vector<cv::Point> points;
        for (size_t i = 0; i < y_vals.size(); ++i) {
            points.emplace_back(static_cast<int>(centerlane_x[i]), static_cast<int>(y_vals[i]));
        }
        cv::polylines(warp_img_show, points, false, cv::Scalar(255, 255, 0), 2);

        if (window0_left_meanx > 220 + margin + 5) {
            biandao_flag = "right_finish";
            right_fit_history.clear();
        }
    }

    count = 1;
    window1_left_meanx_past = window1_left_meanx;
    window1_right_meanx_past = window1_right_meanx;
}

// Hough 直线检测，记录与扫描线相交的 x 值
void Bike::img_HoughLines() {
    line_points_x.clear();
    std::vector<cv::Vec2f> lines;
    cv::HoughLines(edges, lines, 1, CV_PI / 180.0, 80);
    if (!lines.empty()) {
        for (const auto &line : lines) {
            float rho = line[0];
            float theta = line[1];
            double theta_degree = theta * 180.0 / CV_PI;
            if (theta_degree > 90.0) {
                theta_degree = 180.0 - theta_degree;
            }
            std::cout << theta_degree << std::endl;
            if (std::abs(theta_degree) > 35.0) {
                continue;
            } else if (std::abs(theta) < 1e-9) {
                double b = rho;
                line_points_x.push_back(static_cast<int>(b));
            } else {
                double m = -1.0 / std::tan(theta);
                double b = rho / std::sin(theta);
                line_points_x.push_back(static_cast<int>((y - b) / m));
            }
        }
    } else {
        error_flag = 1;
    }
}

// 过滤 Hough 检出的线，分左右更新均值
void Bike::img_HoughLines_filter() {
    left_line_x.clear();
    right_line_x.clear();
    if (!line_points_x.empty()) {
        for (int point_x : line_points_x) {
            if (point_x < dynamic_center_x && point_x > (dynamic_center_x - find_current_x_delta_x)) {
                left_line_x.push_back(point_x);
                cv::circle(warp_img_show, cv::Point(point_x, y), 5, cv::Scalar(255, 255, 255), cv::FILLED);
            } else if (point_x > dynamic_center_x && point_x < (dynamic_center_x + find_current_x_delta_x)) {
                right_line_x.push_back(point_x);
                cv::circle(warp_img_show, cv::Point(point_x, y), 5, cv::Scalar(255, 255, 255), cv::FILLED);
            }
        }

        if (state == State::left || state == State::left_to_center || state == State::center) {
            if (!left_line_x.empty()) {
                leftx_mean = static_cast<int>(std::lround(std::accumulate(left_line_x.begin(), left_line_x.end(), 0.0) /
                                                          static_cast<double>(left_line_x.size())));
                cv::line(warp_img_show, cv::Point(leftx_mean, 0), cv::Point(leftx_mean, 480),
                         cv::Scalar(255, 0, 0), 3);
                error_flag = 0;
            } else {
                error_flag = 1;
            }
        }

        if (state == State::right || state == State::right_to_center || state == State::center) {
            if (!right_line_x.empty()) {
                rightx_mean =
                    static_cast<int>(std::lround(std::accumulate(right_line_x.begin(), right_line_x.end(), 0.0) /
                                                 static_cast<double>(right_line_x.size())));
                cv::line(warp_img_show, cv::Point(rightx_mean, 0), cv::Point(rightx_mean, 480),
                         cv::Scalar(255, 0, 0), 3);
                error_flag = 0;
            } else {
                error_flag = 1;
            }
        }
    } else {
        error_flag = 1;
    }
}

// KMeans 平滑动态中心线（备用功能）
void Bike::img_dynamic_center_task() {
    if (state == State::right || state == State::right_to_center) {
        if (static_cast<int>(rightx_mean_list.size()) != 10) {
            if (error_flag != 1) {
                rightx_mean_list.push_back(rightx_mean);
            }
        } else {
            cv::Mat samples(5, 1, CV_32F);
            for (int i = 0; i < 5; ++i) {
                samples.at<float>(i, 0) = static_cast<float>(rightx_mean_list[5 + i]);
            }
            cv::Mat labels;
            cv::Mat centers;
            cv::kmeans(samples, 2, labels,
                       cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 10, 1.0), 3,
                       cv::KMEANS_PP_CENTERS, centers);
            std::vector<int> count(2, 0);
            for (int i = 0; i < labels.rows; ++i) {
                ++count[labels.at<int>(i, 0)];
            }
            if (count[0] + count[1] == 5) {
                double mean0 = 0.0;
                double mean1 = 0.0;
                int c0 = 0;
                int c1 = 0;
                for (int i = 0; i < labels.rows; ++i) {
                    if (labels.at<int>(i, 0) == 0) {
                        mean0 += samples.at<float>(i, 0);
                        ++c0;
                    } else {
                        mean1 += samples.at<float>(i, 0);
                        ++c1;
                    }
                }
                mean0 = (c0 > 0) ? mean0 / c0 : 0.0;
                mean1 = (c1 > 0) ? mean1 / c1 : 0.0;
                int kmeans_rightx_mean = (count[0] > count[1]) ? static_cast<int>(mean0) : static_cast<int>(mean1);
                if (std::abs(dynamic_center_x - kmeans_rightx_mean) < static_cast<int>(to_center_x) ||
                    std::abs(dynamic_center_x - kmeans_rightx_mean) > static_cast<int>(to_center_x)) {
                    dynamic_center_x = kmeans_rightx_mean - static_cast<int>(to_center_x) + 13;
                }
            }
            rightx_mean_list.clear();
        }
    } else if (state == State::left || state == State::left_to_center) {
        if (static_cast<int>(leftx_mean_list.size()) != 10) {
            if (error_flag != 1) {
                leftx_mean_list.push_back(leftx_mean);
            }
        } else {
            cv::Mat samples(5, 1, CV_32F);
            for (int i = 0; i < 5; ++i) {
                samples.at<float>(i, 0) = static_cast<float>(leftx_mean_list[5 + i]);
            }
            cv::Mat labels;
            cv::Mat centers;
            cv::kmeans(samples, 2, labels,
                       cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 10, 1.0), 3,
                       cv::KMEANS_PP_CENTERS, centers);
            std::vector<int> count(2, 0);
            for (int i = 0; i < labels.rows; ++i) {
                ++count[labels.at<int>(i, 0)];
            }
            if (count[0] + count[1] == 5) {
                double mean0 = 0.0;
                double mean1 = 0.0;
                int c0 = 0;
                int c1 = 0;
                for (int i = 0; i < labels.rows; ++i) {
                    if (labels.at<int>(i, 0) == 0) {
                        mean0 += samples.at<float>(i, 0);
                        ++c0;
                    } else {
                        mean1 += samples.at<float>(i, 0);
                        ++c1;
                    }
                }
                mean0 = (c0 > 0) ? mean0 / c0 : 0.0;
                mean1 = (c1 > 0) ? mean1 / c1 : 0.0;
                int kmeans_leftx_mean = (count[0] > count[1]) ? static_cast<int>(mean0) : static_cast<int>(mean1);
                if (std::abs(dynamic_center_x - kmeans_leftx_mean) < static_cast<int>(to_center_x) ||
                    std::abs(dynamic_center_x - kmeans_leftx_mean) > static_cast<int>(to_center_x)) {
                    dynamic_center_x = kmeans_leftx_mean + static_cast<int>(to_center_x) - 13;
                }
            }
            leftx_mean_list.clear();
        }
    } else {
        dynamic_center_x = 320;
    }
}

// 透视平面坐标 -> 原图坐标的线性求解
std::vector<double> Bike::solve_linear_equations(double x_warp, double y_warp) const {
    double a1 = M.at<double>(2, 0) * x_warp - M.at<double>(0, 0);
    double b1 = M.at<double>(2, 1) * x_warp - M.at<double>(0, 1);
    double c1 = M.at<double>(0, 2) - M.at<double>(2, 2) * x_warp;
    double a2 = M.at<double>(2, 0) * y_warp - M.at<double>(1, 0);
    double b2 = M.at<double>(2, 1) * y_warp - M.at<double>(1, 1);
    double c2 = M.at<double>(1, 2) - M.at<double>(2, 2) * y_warp;

    double determinant = a1 * b2 - a2 * b1;
    if (std::abs(determinant) < 1e-9) {
        return {};
    }

    double x = (c1 * b2 - c2 * b1) / determinant;
    double y_val = (a1 * c2 - a2 * c1) / determinant;
    return {x, y_val};
}

// 点到直线距离
double Bike::distance_to_line(const std::pair<cv::Point2d, cv::Point2d> &lanes,
                              const cv::Point2d &point) const {
    auto pts1 = lanes.first;
    auto pts2 = lanes.second;
    double A = (pts2.y - pts1.y) / (pts2.x - pts1.x + 0.000001);
    double B = -1.0;
    double C = pts1.y - A * pts1.x;
    double X = point.x;
    double Y = point.y;
    return std::abs(A * X + B * Y + C) / std::sqrt(A * A + B * B);
}

// 锥桶检测：利用左右线延长线校验蓝色小目标位置
void Bike::zhuitong_test() {
    if (zhui_delay_count == 0) {
        if (leftlane_x.size() < 15 || rightlane_x.size() < 15) {
            return;
        }
        auto left_pts1_vec = solve_linear_equations(leftlane_x[0], 0);
        auto left_pts2_vec = solve_linear_equations(leftlane_x[14], 480);
        if (left_pts1_vec.size() < 2 || left_pts2_vec.size() < 2) {
            return;
        }
        cv::Point2d left_pts1(left_pts1_vec[0], left_pts1_vec[1]);
        cv::Point2d left_pts2(left_pts2_vec[0], left_pts2_vec[1]);
        double left_k = (left_pts2.y - left_pts1.y) / (left_pts2.x - left_pts1.x + 0.000001);
        double left_b = left_pts1.y - left_k * left_pts1.x;
        cv::line(img, left_pts1, left_pts2, cv::Scalar(0, 255, 255), 5);

        auto right_pts1_vec = solve_linear_equations(rightlane_x[0], 0);
        auto right_pts2_vec = solve_linear_equations(rightlane_x[14], 480);
        if (right_pts1_vec.size() < 2 || right_pts2_vec.size() < 2) {
            return;
        }
        cv::Point2d right_pts1(right_pts1_vec[0], right_pts1_vec[1]);
        cv::Point2d right_pts2(right_pts2_vec[0], right_pts2_vec[1]);
        double right_k = (right_pts2.y - right_pts1.y) / (right_pts2.x - right_pts1.x + 0.000001);
        double right_b = right_pts1.y - right_k * right_pts1.x;
        cv::line(img, right_pts1, right_pts2, cv::Scalar(0, 255, 255), 5);

        cv::Mat hsv;
        cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
        cv::Scalar lower_blue1(100, 50, 40);
        cv::Scalar upper_blue1(160, 255, 255);
        cv::Mat mask;
        cv::inRange(hsv, lower_blue1, upper_blue1, mask);
        cv::Mat res;
        cv::bitwise_and(img, img, res, mask);
        cv::Mat gray;
        cv::cvtColor(res, gray, cv::COLOR_BGR2GRAY);
        cv::Mat thresh;
        cv::threshold(gray, thresh, 0, 255, cv::THRESH_BINARY);
        cv::Mat kernel = cv::Mat::ones(5, 5, CV_8U);
        cv::Mat opening;
        cv::morphologyEx(thresh, opening, cv::MORPH_OPEN, kernel);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(opening, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto &contour : contours) {
            cv::Rect rect = cv::boundingRect(contour);
            int x = rect.x;
            int y_rect = rect.y;
            int w = rect.width;
            int h = rect.height;
            if (w < 50 && w > 20 && h < 120 && h > 50 && static_cast<double>(h) / w > 1.5) {
                double x_middle = (x + x + w) / 2.0;
                double y_middle = (y_rect + y_rect + h) / 2.0;
                double left_x = (y_middle - left_b) / (left_k + 0.000000001);
                double right_x = (y_middle - right_b) / (right_k + 0.000000001);
                if (x_middle < left_x - 20 || x_middle > right_x + 20) {
                    zhuileft_count = 0;
                    zhuiright_count = 0;
                    continue;
                } else {
                    double left_distance = distance_to_line({left_pts1, left_pts2}, {x_middle, y_middle});
                    double right_distance = distance_to_line({right_pts1, right_pts2}, {x_middle, y_middle});
                    cv::rectangle(img, rect, cv::Scalar(0, 255, 0), 2);
                    if (right_distance > left_distance) {
                        ++zhuileft_count;
                    } else {
                        ++zhuiright_count;
                    }
                }
                if (zhuileft_count + zhuiright_count == 5) {
                    if (zhuileft_count > zhuiright_count) {
                        zhui_flag = "left";
                    } else if (zhuiright_count > zhuileft_count) {
                        zhui_flag = "right";
                    }
                    zhuileft_count = 0;
                    zhuiright_count = 0;
                    if (zhui_delay_count == 0) {
                        zhui_delay_count = 1;
                    }
                    cv::rectangle(img, rect, cv::Scalar(0, 0, 255), 2);
                    break;
                }
            }
        }
    }

    if (zhui_delay_count > 0 && zhui_delay_count < 300) {
        ++zhui_delay_count;
    } else if (zhui_delay_count >= 300) {
        zhui_delay_count = 0;
        zhui_flag = "";
        ++zhui_count;
    }
}

// 斑马线检测：阈值 + 腐蚀膨胀 + 边缘 + 等距矩形约束
void Bike::find_zebra_crossing() {
    cv::Mat kernel_Ero = cv::Mat::ones(3, 1, CV_8U);
    cv::Mat kernel_Dia = cv::Mat::ones(5, 1, CV_8U);
    cv::Mat gray_image;
    cv::cvtColor(warp_img_biandao, gray_image, cv::COLOR_BGR2GRAY);
    cv::Mat blurred_image;
    cv::GaussianBlur(gray_image, blurred_image, cv::Size(5, 5), 0);

    cv::Mat thresh;
    cv::threshold(blurred_image, thresh, 230, 255, cv::THRESH_BINARY);
    cv::Mat img_Ero;
    cv::erode(thresh, img_Ero, kernel_Ero, cv::Point(-1, -1), 3);
    cv::Mat img_Dia;
    cv::dilate(img_Ero, img_Dia, kernel_Dia, cv::Point(-1, -1), 1);
    cv::imshow("renxingdao", img_Dia);
    cv::Mat edges_local;
    cv::Canny(img_Dia, edges_local, 30, 120);
    cv::imshow("edge_biandao", edges_local);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(edges_local, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    const int min_wh = 10;
    const int max_wh = 30;
    const int min_h = 30;
    const int max_h = 80;
    std::vector<cv::Rect> rectangles;
    for (const auto &contour : contours) {
        cv::Rect rect = cv::boundingRect(contour);
        if (rect.width >= min_wh && rect.width < max_wh && rect.height >= min_h && rect.height < max_h &&
            static_cast<double>(rect.height) / rect.width >= 4.0) {
            cv::Mat mask = cv::Mat::zeros(gray_image.size(), CV_8U);
            cv::rectangle(warp_img_biandao, rect, cv::Scalar(0, 255, 255), 2);
            cv::drawContours(mask, std::vector<std::vector<cv::Point>>{contour}, -1, 255, cv::FILLED);
            double mean_val = cv::mean(gray_image, mask)[0];
            if (mean_val < 255 && mean_val > 240) {
                rectangles.push_back(rect);
            }
        }
    }

    if (rectangles.size() >= 2) {
        std::sort(rectangles.begin(), rectangles.end(),
                  [](const cv::Rect &a, const cv::Rect &b) { return a.x < b.x; });
        std::vector<double> distances;
        std::vector<double> y_list;
        for (size_t i = 0; i + 1 < rectangles.size(); ++i) {
            distances.push_back(rectangles[i + 1].x - rectangles[i].x);
        }
        for (const auto &rect : rectangles) {
            y_list.push_back((2 * rect.y + rect.height) / 2.0);
        }
        double mean_distance =
            distances.empty() ? 0.0 : std::accumulate(distances.begin(), distances.end(), 0.0) / distances.size();
        double y_mean = y_list.empty() ? 0.0 : std::accumulate(y_list.begin(), y_list.end(), 0.0) / y_list.size();
        bool distance_ok = std::all_of(distances.begin(), distances.end(),
                                       [&](double d) { return std::abs(d - mean_distance) < 10; });
        bool y_ok = std::all_of(y_list.begin(), y_list.end(), [&](double yv) { return std::abs(yv - y_mean) < 5; });
        if (distance_ok && y_ok) {
            for (const auto &rect : rectangles) {
                cv::rectangle(warp_img_biandao, rect, cv::Scalar(0, 255, 255), 2);
            }
            if (banma_count == 0) {
                banma_count = 1;
                banma_flag_counter = 1;
            } else if (banma_count > 0 && banma_count < 10) {
                ++banma_flag_counter;
            } else if (banma_count == 10) {
                if (banma_flag_counter >= 3) {
                    banma_confirmed = true;
                    banma_count = 0;
                    banma_flag_counter = 0;
                    std::cout << "Zebra crossing detected." << std::endl;
                } else {
                    banma_count = 0;
                    banma_flag_counter = 0;
                    std::cout << "No zebra crossing detected." << std::endl;
                }
            }
        }
    }
    if (banma_count > 0 && banma_count < 10) {
        ++banma_count;
    }
}

// HSV 过滤蓝色和白色，保留变道标识区域
void Bike::keep_blue_and_white() {
    cv::Mat hsv_image;
    cv::cvtColor(warp_img_biandao, hsv_image, cv::COLOR_BGR2HSV);
    cv::Scalar lower_blue(100, 50, 50);
    cv::Scalar upper_blue(130, 255, 255);
    cv::Scalar lower_white(0, 0, 200);
    cv::Scalar upper_white(180, 30, 255);

    cv::Mat blue_mask, white_mask;
    cv::inRange(hsv_image, lower_blue, upper_blue, blue_mask);
    cv::inRange(hsv_image, lower_white, upper_white, white_mask);
    cv::Mat combined_mask;
    cv::bitwise_or(blue_mask, white_mask, combined_mask);
    cv::bitwise_and(warp_img_biandao, warp_img_biandao, warp_img_biandao, combined_mask);
}

// 检测蓝色矩形箭头，判定左/右变道
void Bike::detect_blue_rectangle() {
    cv::Mat hsv_image;
    cv::cvtColor(warp_img_biandao, hsv_image, cv::COLOR_BGR2HSV);
    cv::Scalar lower_blue(90, 50, 50);
    cv::Scalar upper_blue(130, 255, 255);
    cv::Mat blue_mask;
    cv::inRange(hsv_image, lower_blue, upper_blue, blue_mask);
    cv::Mat blue_image;
    cv::bitwise_and(warp_img_biandao, warp_img_biandao, blue_image, blue_mask);

    cv::Mat gray_image;
    cv::cvtColor(blue_image, gray_image, cv::COLOR_BGR2GRAY);
    cv::Mat erode_img;
    cv::Mat kernel = cv::Mat::ones(3, 3, CV_8U);
    cv::erode(gray_image, erode_img, kernel, cv::Point(-1, -1), 1);
    cv::Mat img_binary;
    cv::threshold(erode_img, img_binary, 30, 255, cv::THRESH_BINARY);
    cv::Mat edges_local;
    cv::medianBlur(img_binary, edges_local, 7);
    cv::Mat kernel_dilate = cv::Mat::ones(17, 17, CV_8U);
    cv::dilate(edges_local, edges_local, kernel_dilate, cv::Point(-1, -1), 1);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(edges_local, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    int d1 = 5;
    int d2 = 3;
    for (const auto &contour : contours) {
        cv::Rect rect = cv::boundingRect(contour);
        if (rect.width > 30 && rect.height > 50) {
            cv::rectangle(warp_img_biandao, cv::Rect(rect.x + d1, rect.y + d2, rect.width - 2 * d1,
                                                     rect.height - 2 * d2),
                          cv::Scalar(0, 255, 0), 2);
            cv::Mat roi = img_binary(rect);
            cv::Mat left_roi = roi(cv::Rect(0, 0, rect.width / 3, rect.height));
            cv::Mat right_roi = roi(cv::Rect(2 * rect.width / 3, 0, rect.width / 3, rect.height));
            int left_black_pixels = cv::countNonZero(left_roi);
            int right_black_pixels = cv::countNonZero(right_roi);
            if (left_black_pixels < right_black_pixels) {
                std::cout << "left" << std::endl;
                biandao_flag = "left";
            } else {
                std::cout << "right" << std::endl;
                biandao_flag = "right";
            }
            break;
        }
    }
}

// 发送启动指令（此处为打印示例）
void Bike::send_start_command() {
    std::cout << "START" << std::endl;
    banma_start_flag = 1;
}

// 发送停车指令（此处为打印示例）
void Bike::send_stop_command() {
    std::cout << "STOP" << std::endl;
    cputime_seconds = toSeconds(std::chrono::steady_clock::now());
    banma_stop_flag = 1;
}

// 根据锥桶检测结果切换行驶状态
void Bike::state_change() {
    if (zhui_flag == "left") {
        state = State::right_to_center;
    } else if (zhui_flag == "right") {
        state = State::left_to_center;
    } else {
        state = State::center;
    }
}

// 循迹控制占位，当前仅清空中线缓存
void Bike::xunji() {
    centerlane_x.clear();
    leftcenter_x.clear();
    rightcenter_x.clear();
}

// 主流程：打开视频、逐帧处理并展示结果
int main() {
    // 读取用户输入的视频路径
    std::string video_path;
    std::cout << "Enter video path: ";
    std::getline(std::cin, video_path);
    if (video_path.empty()) {
        std::cerr << "No path provided, exit." << std::endl;
        return 1;
    }

    // 创建视频读取器，并从指定帧开始播放
    cv::VideoCapture capture(video_path);
    int start_frame = 0;
    capture.set(cv::CAP_PROP_POS_FRAMES, start_frame - 1);

    // 初始化算法主体与计时变量
    Bike bike;
    auto frame_counter_now = std::chrono::steady_clock::now();
    auto frame_counter_past = frame_counter_now;

    if (!capture.isOpened()) {
        std::cerr << "Cannot open video file" << std::endl;
        return 1;
    }

    // 主循环：逐帧读取、处理、显示
    while (true) {
        // 帧计数与 FPS 输出
        ++bike.frame_count;
        frame_counter_now = std::chrono::steady_clock::now();
        double fps = 1.0 / std::chrono::duration<double>(frame_counter_now - frame_counter_past).count();
        std::cout << "fps:" << fps << std::endl;
        std::cout << "frame_count:" << bike.frame_count << std::endl;

        // 读取一帧
        cv::Mat frame;
        bool ret = capture.read(frame);
        if (!ret || frame.empty()) {
            break;
        }
        // 图像预处理与车道线检测
        bike.img = frame;
        bike.img_preprocess();
        bike.chuangkou();
        // 锥桶 / 状态处理与斑马线 / 变道检测
        if (bike.zhui_count < 2) {
            bike.zhuitong_test();
            bike.state_change();
        } else {
            if (!bike.banma_confirmed) {
                bike.find_zebra_crossing();
            } else {
                if (bike.banma_stop_flag == 0) {
                    bike.send_stop_command();
                }
                if (bike.biandao_flag == "0") {
                    bike.keep_blue_and_white();
                    bike.detect_blue_rectangle();
                }
                double now_seconds = toSeconds(std::chrono::steady_clock::now());
                if (bike.banma_start_flag == 0 && now_seconds - bike.cputime_seconds > 3.0) {
                    bike.send_start_command();
                }
            }
        }
        // 循迹控制占位
        bike.xunji();

        // 显示各类调试窗口
        cv::imshow("img", bike.warp_img);
        cv::imshow("edges", bike.edges);
        cv::imshow("img_show", bike.warp_img_show);
        cv::imshow("img_zhuitong", bike.img);
        cv::imshow("img_biandao", bike.warp_img_biandao);
        frame_counter_past = frame_counter_now;
        // 按 q 退出
        if (cv::waitKey(1) == 'q') {
            break;
        }
    }

    capture.release();
    cv::destroyAllWindows();
    return 0;
}
