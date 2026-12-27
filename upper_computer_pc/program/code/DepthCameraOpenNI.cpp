#include "DepthCameraOpenNI.h"
#include <iostream>
#include "my_log.h"

using namespace openni;
using namespace cv;

DepthCameraOpenNI::DepthCameraOpenNI() {}

DepthCameraOpenNI::~DepthCameraOpenNI() {
    close();
}

bool DepthCameraOpenNI::open() {
    if (m_opened)
        return true;

    // 1. 初始化 OpenNI
    if (OpenNI::initialize() != STATUS_OK) {
        std::cerr << "OpenNI 初始化失败: "
                  << OpenNI::getExtendedError() << std::endl;
        return false;
    }

    // 2. 打开设备
    if (m_device.open(ANY_DEVICE) != STATUS_OK) {
        std::cerr << "无法打开深度设备: "
                  << OpenNI::getExtendedError() << std::endl;
        return false;
    }

    // 3. 创建深度流
    if (m_device.getSensorInfo(SENSOR_DEPTH) == nullptr) {
        std::cerr << "未检测到深度传感器" << std::endl;
        return false;
    }

    if (m_depthStream.create(m_device, SENSOR_DEPTH) != STATUS_OK) {
        std::cerr << "无法创建深度流: "
                  << OpenNI::getExtendedError() << std::endl;
        return false;
    }

    // 4. 启动深度流
    if (m_depthStream.start() != STATUS_OK) {
        std::cerr << "无法启动深度流: "
                  << OpenNI::getExtendedError() << std::endl;
        return false;
    }

    m_opened = true;
    return true;
}

bool DepthCameraOpenNI::grab() {
    if (!m_opened)
        return false;

    if (m_depthStream.readFrame(&m_frame) != STATUS_OK)
        return false;

    if (!m_frame.isValid())
        return false;

    // 原始深度数据 (16位，单位 mm)
    const DepthPixel* depthData =
        reinterpret_cast<const DepthPixel*>(m_frame.getData());

    m_depthRaw = Mat(
        m_frame.getHeight(),
        m_frame.getWidth(),
        CV_16UC1,
        (void*)depthData
    ).clone();   // clone 防止 OpenNI 内存被覆盖

    generateColorDepth();
    return true;
}

const cv::Mat& DepthCameraOpenNI::getFrame(int Channel) const {
    if (Channel == 1)
        return m_depthColor;

    
    return m_depthRaw;
}

void DepthCameraOpenNI::close() {
    if (!m_opened)
        return;

    m_depthStream.stop();
    m_depthStream.destroy();
    m_device.close();
    OpenNI::shutdown();

    m_opened = false;
}

bool DepthCameraOpenNI::isOpened() const {
    return m_opened;
}

void DepthCameraOpenNI::generateColorDepth() {
    if (m_depthRaw.empty())
        return;

    // 假设最大深度 5m (5000mm)，映射到 0~255
    Mat depth8U;
    m_depthRaw.convertTo(depth8U, CV_8U, 255.0 / 5000.0);
    // LOG_INFO("DepthCameraOpenNI::getFrame","grey: %d", m_depthRaw.at<uint16_t>(m_depthRaw.cols/2, m_depthRaw.rows/2) );

    applyColorMap(depth8U, m_depthColor, COLORMAP_JET);
}
