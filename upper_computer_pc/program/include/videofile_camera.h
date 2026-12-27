#pragma once

#include <opencv2/opencv.hpp>
#include "icamera.h"
#include <string>

/**
 * @brief Implementation of ICamera interface for reading video files frame by frame
 * Each call to grab() reads the next frame from the video file
 */
class VideoFileCamera : public ICamera {
public:
    VideoFileCamera(const std::string& video_path);
    ~VideoFileCamera() override;

    // Implementation of ICamera interface
    bool open() override;
    bool grab() override;
    const cv::Mat& getFrame(int Channel = 0) const override;
    void close() override;
    bool isOpened() const override;

    // Specific configuration for video file camera
    void setVideoPath(const std::string& video_path) { video_path_ = video_path; }

    // 斑马线检测接口
    int detectZebraByRises(int col_start, int col_end,
                        int row_start, int row_end,
                        int row_step,
                        int rises_thresh,
                        int min_hit_rows,
                        int consecutive_frames,
                        bool reset=false) override;

private:
    cv::VideoCapture cap_;
    cv::Mat frame_;
    std::string video_path_;

    // 斑马线检测状态
    bool zebra_locked_ = false;
    int zebra_consec_hit_ = 0;
};