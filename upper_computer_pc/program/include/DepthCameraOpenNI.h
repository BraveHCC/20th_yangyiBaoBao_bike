#pragma once

#include "icamera.h"
#include <OpenNI.h>
#include <opencv2/opencv.hpp>

/**
 * @brief 基于 OpenNI 的深度相机实现
 */
class DepthCameraOpenNI : public ICamera {
public:
    DepthCameraOpenNI();
    ~DepthCameraOpenNI() override;

    /// 打开深度相机
    bool open() override;

    /// 采集一帧深度数据
    bool grab() override;

    /// 获取图像
    /// channel = 0 : 原始深度图 (CV_16UC1, 单位 mm)
    /// channel = 1 : 伪彩色深度图 (CV_8UC3)
    const cv::Mat& getFrame(int Channel = 0) const override;

    /// 关闭相机
    void close() override;

    /// 是否已经打开
    bool isOpened() const override;

private:
    void generateColorDepth();   // 深度图可视化处理

private:
    openni::Device       m_device;
    openni::VideoStream m_depthStream;
    openni::VideoFrameRef m_frame;

    cv::Mat m_depthRaw;      // CV_16UC1
    cv::Mat m_depthColor;    // CV_8UC3

    bool m_opened = false;
};
