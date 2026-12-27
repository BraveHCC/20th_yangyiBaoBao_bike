#include "videofile_camera.h"
#include <iostream>
#include "my_log.h"
#include <algorithm>

/* -----------------------------斑马线上升沿统计（仅认255）-------------------------------- */
static inline int countRisesInRowRange_255Only(const uchar* row_ptr, int x0, int x1) {
    int rises = 0;
    int prev = (row_ptr[x0] == 255) ? 1 : 0;
    for (int x = x0 + 1; x <= x1; ++x) {
        int cur = (row_ptr[x] == 255) ? 1 : 0;  // 只认255
        if (prev == 0 && cur == 1) ++rises;
        prev = cur;
    }
    return rises;
}

VideoFileCamera::VideoFileCamera(const std::string& video_path)
    : video_path_(video_path) {
        // open();
}

VideoFileCamera::~VideoFileCamera() {
    close();
}

bool VideoFileCamera::open() {
    cap_.open(video_path_);
    if (!cap_.isOpened()) {
        LOG_ERROR("[VideoFileCamera]", "Failed to open video file: %s",video_path_);
        return false;
    }

    LOG_INFO("[VideoFileCamera]", "open video file: %s",video_path_);
    return true;
}

bool VideoFileCamera::grab() {
    if (!cap_.isOpened()) {
        std::cerr << "[VideoFileCamera] grab() called but video file not open." << std::endl;
        return false;
    }

    // 尝试读取一帧
    if (!cap_.read(frame_) || frame_.empty()) {
        // 到结尾了 → 跳回第一帧
        std::cerr << "[VideoFileCamera] End of video. Rewinding to start..." << std::endl;

        cap_.set(cv::CAP_PROP_POS_FRAMES, 0);  // 回到帧 0

        // 再读一帧（必须再读一次，否则会停住）
        if (!cap_.read(frame_) || frame_.empty()) {
            std::cerr << "[VideoFileCamera] Failed to rewind video." << std::endl;
            return false; // 真的坏掉才 false
        }
    }

    return true;
}

const cv::Mat& VideoFileCamera::getFrame(int channel) const {
    return frame_;
}

void VideoFileCamera::close() {
    if (cap_.isOpened()) {
        cap_.release();
    }
}

bool VideoFileCamera::isOpened() const {
    return cap_.isOpened();
}

int VideoFileCamera::detectZebraByRises(int col_start, int col_end,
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

    // 已确认：直接返回1，并且不再扫描（省算力）
    if (zebra_locked_) return 1;

    if (frame_.empty()) {
        zebra_consec_hit_ = 0;
        return 0;
    }

    // 确保是单通道二值图
    cv::Mat edges;
    if (frame_.channels() == 3) {
        cv::cvtColor(frame_, edges, cv::COLOR_BGR2GRAY);
        // 视频压缩可能会导致像素值不纯，做一下二值化
        cv::threshold(edges, edges, 200, 255, cv::THRESH_BINARY);
    } else {
        edges = frame_;
    }

    if (edges.type() != CV_8UC1) {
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

    // 单帧：抽样行扫描
    int hit_rows = 0;
    for (int y = row_start; y <= row_end; y += row_step) {
        const uchar* p = edges.ptr<uchar>(y);
        int rises = countRisesInRowRange_255Only(p, col_start, col_end);

        if (rises > rises_thresh) {
            ++hit_rows;
            if (hit_rows >= min_hit_rows) break;  // 单帧达标提前退出
        }
    }

    const bool frame_hit = (hit_rows >= min_hit_rows);

    // 多帧：连续命中确认
    if (frame_hit) {
        ++zebra_consec_hit_;
        if (zebra_consec_hit_ >= consecutive_frames) {
            zebra_locked_ = true;   // 锁存：以后不再扫描
            return 1;
        }
    } else {
        zebra_consec_hit_ = 0;
    }

    return 0;
}