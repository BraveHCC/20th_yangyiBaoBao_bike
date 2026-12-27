#pragma once

#include <opencv2/opencv.hpp>

// 逆透视参数（相机 + 输出鸟瞰区域）
struct IPMParams {
    // 3x3 相机内参矩阵 K
    cv::Mat K;          // CV_64F, 3x3

    // 相机外参（可调）
    double H_cam;       // 相机离地高度（单位自定：米等）
    double yawDeg;      // 偏航角（绕 Z 轴）
    double pitchDeg;    // 俯仰角（绕 X 轴）
    double rollDeg;     // 滚转角（绕 Y 轴）

    // 鸟瞰图地面范围（世界坐标系）
    // X: 前后方向, Y: 左右方向
    double xMin;
    double xMax;
    double yMin;
    double yMax;

    // 每米多少像素（输出鸟瞰分辨率）
    double ppm;

    IPMParams()
        : H_cam(1.5),       // 相机离地高度（单位：米）
          yawDeg(0.0),      // 偏航角 Yaw（绕 Z 轴逆时针旋转）
          pitchDeg(0.0),    // 俯仰角 Pitch（绕 X 轴旋转）
          rollDeg(0.0),     // 滚转角 Roll（绕 Y 轴旋转）
          xMin(0.0),        // 鸟瞰图 X 轴范围（前后方向）   米
          xMax(20.0),
          yMin(-5.0),       // 鸟瞰图 Y 轴范围（左右方向）   米
          yMax(5.0),
          // ppm：pixels per meter（每米多少像素）
          // 值越大，输出鸟瞰图越清晰，但图像越大、计算越慢。
          ppm(50.0) {}
};

// IPM：Inverse Perspective Mapping
class IPM {
public:
    explicit IPM(const IPMParams& params);

    // 可在运行时改变姿态 / 高度 / 输出区域
    void setPose(double yawDeg, double pitchDeg, double rollDeg);
    void setHeight(double H_cam);
    void setROI(double xMin, double xMax, double yMin, double yMax);
    void setResolution(double ppm);

    // 传统接口：使用 params_ 中设置好的 ROI+ppm
    cv::Mat apply(const cv::Mat& img);

    // ⭐ 新接口：根据整张原图（例如 640x480）自动计算地面 ROI，
    // 对原图每个像素做逆透视，生成完整鸟瞰/透视图
    cv::Mat applyFull(const cv::Mat& img);

    // 取到单应矩阵（调试用）
    cv::Mat getH_g2i() const { return H_g2i_.clone(); } // ground -> image
    cv::Mat getH_i2g() const { return H_i2g_.clone(); } // image  -> ground

    // ✅ 新增：最终用于像素点变换的单应矩阵：image 像素 -> birdview 像素
    cv::Mat getH_img2bev();

private:
    IPMParams params_;

    cv::Mat H_g2i_;   // 地面 -> 图像 的单应矩阵
    cv::Mat H_i2g_;   // 图像 -> 地面 的单应矩阵

    bool needUpdate_; // 参数是否修改，需要重新计算 H

    // 内部：根据当前参数计算 H_g2i_ / H_i2g_
    void updateHomography();

    // 工具函数：由 yaw/pitch/roll 生成旋转矩阵（世界 -> 相机）
    static cv::Mat rotationFromYPR(double yawDeg, double pitchDeg, double rollDeg);
};
