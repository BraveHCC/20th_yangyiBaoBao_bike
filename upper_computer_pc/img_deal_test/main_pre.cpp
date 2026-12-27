#include <opencv2/opencv.hpp>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "pre_deal/preprocess.h"

enum class TurnDir { Unknown, Left, Right };

// —— 单帧转向标检测：完全按你原来的“蓝->灰->腐蚀->阈值->滤波->膨胀->轮廓->左右1/3计数” ——
// static TurnDir detect_turn_sign_once(const cv::Mat& warped_bgr, cv::Rect* out_rect = nullptr) {
//     if (warped_bgr.empty() || warped_bgr.channels() != 3) return TurnDir::Unknown;

//     cv::Mat hsv;
//     cv::cvtColor(warped_bgr, hsv, cv::COLOR_BGR2HSV);
//     cv::imshow("hsv", hsv);

//     cv::Mat blue_mask;
//     cv::inRange(hsv, cv::Scalar(90, 50, 50), cv::Scalar(130, 255, 255), blue_mask);
//     cv::imshow("blue_mask", blue_mask);

//     cv::Mat blue_image;
//     cv::bitwise_and(warped_bgr, warped_bgr, blue_image, blue_mask);
//     cv::imshow("blue_image", blue_image);


//     cv::Mat gray;
//     cv::cvtColor(blue_image, gray, cv::COLOR_BGR2GRAY);
//     cv::imshow("gray", gray);


//     cv::Mat eroded;
//     cv::erode(gray, eroded, cv::Mat::ones(3, 3, CV_8U), cv::Point(-1, -1), 1);
//     cv::imshow("eroded", eroded);


//     cv::Mat bin;
//     cv::threshold(eroded, bin, 30, 255, cv::THRESH_BINARY);
//     cv::imshow("bin", bin);


//     cv::Mat filtered;
//     cv::medianBlur(bin, filtered, 5);
//     // cv::dilate(filtered, filtered, cv::Mat::ones(17, 17, CV_8U), cv::Point(-1, -1), 1);
//     cv::imshow("filtered", filtered);


//     std::vector<std::vector<cv::Point>> contours;
//     cv::findContours(filtered, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
//     // cv::imshow("contours", contours);

//     cv::Rect best;
//     int best_area = 0;

//     for (const auto& c : contours) {
//         cv::Rect rect = cv::boundingRect(c);
//         if (rect.width > 30 && rect.height > 50) {
//             int area = rect.area();
//             if (area > best_area) {
//                 best_area = area;
//                 best = rect;
//             }
//         }
//     }

//     if (best_area <= 0) return TurnDir::Unknown;
//     if (out_rect) *out_rect = best;

//     cv::Mat roi = bin(best);
//     int w3 = best.width / 3;
//     if (w3 <= 0) return TurnDir::Unknown;

//     int left_white  = cv::countNonZero(roi(cv::Rect(0, 0, w3, best.height)));
//     int right_white = cv::countNonZero(roi(cv::Rect(2 * w3, 0, w3, best.height)));

//     // 差值门限：防止噪声随便判方向
//     const int kMinDiff = 120;
//     if (std::abs(left_white - right_white) < kMinDiff) return TurnDir::Unknown;

//     return (left_white < right_white) ? TurnDir::Right : TurnDir::Left;
// }
static TurnDir detect_turn_sign_once(const cv::Mat& warped_bgr, cv::Rect* out_rect = nullptr) {
    if (warped_bgr.empty() || warped_bgr.channels() != 3) return TurnDir::Unknown;

    cv::Mat hsv;
    cv::cvtColor(warped_bgr, hsv, cv::COLOR_BGR2HSV);
    cv::imshow("hsv", hsv);

    cv::Mat blue_mask;
    cv::inRange(hsv, cv::Scalar(90, 50, 50), cv::Scalar(130, 255, 255), blue_mask);
    cv::imshow("blue_mask", blue_mask);
    // // （可选但强烈建议）对 mask 做清理，减少碎噪声
    // cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5,5));
    // cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_OPEN,  k);
    // cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_CLOSE, k);

    // 1) 用 blue_mask 找最大蓝色区域（先定位候选牌子）
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(blue_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    cv::Rect best;
    int best_area = 0;
    for (const auto& c : contours) {
        cv::Rect r = cv::boundingRect(c);
        if (r.width > 30 && r.height > 50) {
            int area = r.area();
            if (area > best_area) { best_area = area; best = r; }
        }
    }
    if (best_area <= 0) return TurnDir::Unknown;

    // // （可选）给 best 扩一点边界，避免裁切太紧把箭头边缘切掉
    // int pad = 8;
    // best.x = std::max(0, best.x - pad);
    // best.y = std::max(0, best.y - pad);
    // best.width  = std::min(warped_bgr.cols - best.x, best.width + 2*pad);
    // best.height = std::min(warped_bgr.rows - best.y, best.height + 2*pad);

    if (out_rect) *out_rect = best;

    // 2) 只截取 ROI 来做后续蓝->灰->腐蚀->阈值->滤波
    cv::Mat roi_bgr  = warped_bgr(best);
    cv::Mat roi_mask = blue_mask(best);
    // cv::imshow("roi_bgr", roi_bgr);
    // cv::imshow("roi_mask", roi_mask);    

    cv::Mat roi_blue;
    cv::bitwise_and(roi_bgr, roi_bgr, roi_blue, roi_mask);
    // cv::imshow("roi_blue", roi_blue);    

    cv::Mat gray;
    cv::cvtColor(roi_blue, gray, cv::COLOR_BGR2GRAY);
    cv::imshow("gray", gray);       

    cv::Mat eroded;
    cv::erode(gray, eroded, cv::Mat::ones(3, 3, CV_8U), cv::Point(-1, -1), 1);
    cv::imshow("eroded", eroded);

    cv::Mat bin;
    cv::threshold(eroded, bin, 30, 255, cv::THRESH_BINARY);
    cv::imshow("bin", bin);

    cv::Mat filtered;
    cv::GaussianBlur(bin, filtered, cv::Size(3, 3), 0);
    // cv::dilate(filtered, filtered, cv::Mat::ones(3, 3, CV_8U), cv::Point(-1, -1), 1);  //不需要膨胀
    cv::imshow("filtered", filtered);

    // 3) 方向判定：在 ROI 内做左右1/3计数（注意：这里 ROI 坐标从 0 开始）
    int w3 = filtered.cols / 3;
    if (w3 <= 0) return TurnDir::Unknown;

    int left_white  = cv::countNonZero(filtered(cv::Rect(0, 0, w3, filtered.rows)));
    int right_white = cv::countNonZero(filtered(cv::Rect(2*w3, 0, w3, filtered.rows)));

    const int kMinDiff = 120;
    if (std::abs(left_white - right_white) < kMinDiff) return TurnDir::Unknown;

    return (left_white < right_white) ? TurnDir::Right : TurnDir::Left;
}




struct TurnDetector {
    bool enabled = false;
    bool locked = false;
    TurnDir result = TurnDir::Unknown;

    TurnDir last = TurnDir::Unknown;
    int same_count = 0;
    int need_same_frames = 5;

    void reset() {
        enabled = false;
        locked = false;
        result = TurnDir::Unknown;
        last = TurnDir::Unknown;
        same_count = 0;
    }

    // 返回：Unknown/Left/Right（确认后会一直输出确认结果）
    TurnDir update(const cv::Mat& warped_bgr, cv::Mat* debug_draw = nullptr) {
        if (!enabled) return TurnDir::Unknown;
        if (locked) return result;

        cv::Rect r;
        TurnDir d = detect_turn_sign_once(warped_bgr, &r);

        if (debug_draw && d != TurnDir::Unknown) {
            cv::rectangle(*debug_draw, r, cv::Scalar(0, 255, 0), 2);
            cv::putText(*debug_draw,
                        (d == TurnDir::Left ? "TURN:LEFT" : "TURN:RIGHT"),
                        cv::Point(r.x, std::max(0, r.y - 5)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
        }

        if (d == TurnDir::Unknown) {
            same_count = 0;
            last = TurnDir::Unknown;
            return TurnDir::Unknown;
        }

        if (d == last) same_count++;
        else { last = d; same_count = 1; }

        if (same_count >= need_same_frames) {
            result = last;
            // 你要锁存就打开这两行：
            // locked = true;
            // enabled = false;
            return result;
        }

        return TurnDir::Unknown;
    }
};

static inline bool is_yes(const std::string& s) {
    return (s == "y" || s == "Y" || s == "yes" || s == "Yes" || s == "YES");
}

static inline bool is_absolute_path_win(const std::string& p) {
    if (p.size() > 1 && p[1] == ':') return true;
    if (!p.empty() && (p[0] == '\\' || p[0] == '/')) return true;
    return false;
}

int main() {
    std::string mode;
    std::cout << "Select input mode (image/video): ";
    std::getline(std::cin, mode);
    if (mode.empty()) return 1;

    const std::string save_dir = "E:\\A_yangyi\\SmartCar_Big_Bike\\资料\\山大\\video\\generate\\";

    bool save_warped_video = false;
    std::cout << "Save warped video? (y/n): ";
    std::string warped_choice;
    std::getline(std::cin, warped_choice);
    if (is_yes(warped_choice)) save_warped_video = true;

    std::string warped_name = "warped_output.mp4";
    if (save_warped_video) {
        std::cout << "Enter warped output filename (leave empty for warped_output.mp4): ";
        std::string u; std::getline(std::cin, u);
        if (!u.empty()) warped_name = u;
        if (warped_name.find('.') == std::string::npos) warped_name += ".mp4";
    }
    std::string warped_path = is_absolute_path_win(warped_name) ? warped_name : (save_dir + warped_name);

    cv::VideoWriter warped_writer;
    bool warped_writer_initialized = false;

    double writer_fps = 30.0;
    ImagePreprocessor preprocessor;

    ZebraDetector zebra(ZebraParams{
        160, 440, 200, 450,
        3,    // row_step
        8,    // rises_thresh
        10,   // min_hit_rows
        5     // consecutive_frames
    });

    TurnDetector turn;
    turn.need_same_frames = 5;

    auto process_frame = [&](const cv::Mat& input) {
        cv::Size warp_size(input.cols, input.rows);

        cv::imshow("Original", input);

        // 透视用的 warped1（你原来就有）
        cv::Mat warped1;
        cv::warpPerspective(input, warped1, preprocessor.getPerspectiveMatrix(), warp_size);
        // cv::imshow("warped1", warped1);

        // 拉伸 + 平滑 + 双边
        cv::Mat stretched;
        preprocessor.applyLinearStretchColorPercent(input, stretched, 20.0, 98.0, 0.0, 255.0);

        cv::Mat lowpass;
        preprocessor.applyLowpassFilter(stretched, lowpass, 3, 1.0);

        cv::Mat bilateral;
        cv::bilateralFilter(lowpass, bilateral, 5, 75, 75);

        // warped（用于边缘/斑马线）
        cv::Mat warped;
        cv::warpPerspective(bilateral, warped, preprocessor.getPerspectiveMatrix(), warp_size);
        cv::imshow("Warped", warped);

        // 保存 warped
        if (save_warped_video) {
            if (!warped_writer_initialized) {
                int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
                warped_writer_initialized = warped_writer.open(warped_path, fourcc, writer_fps, warped.size(), true);
                if (!warped_writer_initialized) std::cerr << "Failed to open warped writer: " << warped_path << "\n";
            }
            if (warped_writer_initialized) warped_writer.write(warped);
        }

        // 灰度
        cv::Mat warped_gray;
        cv::cvtColor(warped, warped_gray, cv::COLOR_BGR2GRAY);

        // 自适应二值化（你原逻辑）
        int white_threshold = 255;
        cv::Mat thresholded;
        while (true) {
            cv::threshold(warped_gray, thresholded, white_threshold, 255, cv::THRESH_BINARY);
            double sum_val = cv::sum(thresholded)[0];
            if (sum_val > 1200000.0) break;
            white_threshold -= 5;
            if (white_threshold < 0) { white_threshold = 0; break; }
        }
        // cv::imshow("Thresholded", thresholded);

        // 边缘 + 形态
        cv::Mat edges;
        cv::Canny(thresholded, edges, 0, 150);

        cv::dilate(edges, edges, cv::Mat::ones(5, 5, CV_8U), cv::Point(-1, -1), 2);
        cv::morphologyEx(edges, edges, cv::MORPH_CLOSE,
                         cv::getStructuringElement(cv::MORPH_RECT, cv::Size(4, 4)));

        // ROI mask（你原来的固定点）
        cv::Mat edges_mask = cv::Mat::zeros(480, 640, CV_8U);
        std::vector<cv::Point> pts{{10, 0}, {630, 0}, {455, 480}, {190, 480}};
        cv::fillPoly(edges_mask, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(255));

        cv::Mat edges_cropped;
        cv::bitwise_and(edges, edges, edges_cropped, edges_mask);

        // debug 图：给 zebra 画线用（不污染 edges_cropped）
        cv::Mat zebra_dbg = edges_cropped.clone();

        bool zebra_ok = zebra.update(edges_cropped, &zebra_dbg);
        // cv::imshow("edges_cropped", edges_cropped);
        // cv::imshow("zebra_dbg", zebra_dbg);
        zebra_ok = 1;
        // 斑马线确认后开启转向标检测（你原逻辑）
        if (zebra_ok && !turn.enabled && !turn.locked) {
            turn.enabled = true;
            std::cout << "[Zebra] detected, enable turn sign detection.\n";
        }

        // 转向标检测（在 warped1 上）
        TurnDir tr = turn.update(warped, &warped);
        if (tr != TurnDir::Unknown) {
            std::cout << "[TurnSign] CONFIRMED = " << (tr == TurnDir::Left ? "LEFT" : "RIGHT") << "\n";
        }
        cv::imshow("warped1_with_turn", warped);
    };

    if (mode == "video" || mode == "Video") {
        std::string video_path;
        std::cout << "Enter video path: ";
        std::getline(std::cin, video_path);
        if (video_path.empty()) return 1;

        cv::VideoCapture cap(video_path);
        if (!cap.isOpened()) return 1;

        double cap_fps = cap.get(cv::CAP_PROP_FPS);
        if (cap_fps > 0.0) writer_fps = cap_fps;

        cv::Mat frame;
        bool paused = false;
        std::cout << "Controls: [Space]=Pause/Resume, [N]=Step (when paused), [Q]/ESC=Quit\n";

        while (true) {
            if (!paused) {
                if (!cap.read(frame) || frame.empty()) break;
                process_frame(frame);
            }

            int key = cv::waitKey(paused ? 30 : 1);
            if (key == 'q' || key == 'Q' || key == 27) break;
            if (key == ' ') { paused = !paused; std::cout << (paused ? "[Paused]\n" : "[Resume]\n"); }
            if ((key == 'n' || key == 'N') && paused) {
                if (!cap.read(frame) || frame.empty()) break;
                process_frame(frame);
            }
        }
        cap.release();
    } else {
        std::string image_path = mode;
        if (mode == "image" || mode == "Image") {
            std::cout << "Enter image path: ";
            std::getline(std::cin, image_path);
        }
        cv::Mat img = cv::imread(image_path);
        if (img.empty()) return 1;
        writer_fps = 1.0;

        process_frame(img);
        cv::waitKey(0);
    }

    if (warped_writer.isOpened()) warped_writer.release();
    cv::destroyAllWindows();
    return 0;
}
