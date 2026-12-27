#include "car_robot/IPM.h"
#include <cmath>
#include <vector>
#include <stdexcept>
#include <algorithm>

using namespace cv;

// 角度转弧度
static inline double deg2rad(double deg) {
    return deg * CV_PI / 180.0;
}

IPM::IPM(const IPMParams& params)
    : params_(params),
      needUpdate_(true)
{
    // 确保 K 是 3x3 double
    if (params_.K.empty()) {
        throw std::runtime_error("IPMParams.K is empty!");
    }
    if (params_.K.type() != CV_64F) {
        params_.K.convertTo(params_.K, CV_64F);
    }
}

// 根据 yaw / pitch / roll 生成旋转矩阵 (世界 -> 相机)
Mat IPM::rotationFromYPR(double yawDeg, double pitchDeg, double rollDeg) {
    double yaw   = deg2rad(yawDeg);
    double pitch = deg2rad(pitchDeg);
    double roll  = deg2rad(rollDeg);

    Mat Rz = (Mat_<double>(3,3) <<
        std::cos(yaw), -std::sin(yaw), 0,
        std::sin(yaw),  std::cos(yaw), 0,
        0,              0,             1);

    Mat Rx = (Mat_<double>(3,3) <<
        1, 0,              0,
        0, std::cos(pitch), -std::sin(pitch),
        0, std::sin(pitch),  std::cos(pitch));

    Mat Ry = (Mat_<double>(3,3) <<
         std::cos(roll), 0, std::sin(roll),
         0,              1, 0,
        -std::sin(roll), 0, std::cos(roll));

    // 旋转顺序可根据习惯修改，这里使用 R = Rz * Ry * Rx
    Mat R = Rz * Ry * Rx;   // 世界 -> 相机
    return R;
}

// ----- 参数修改接口 -----

void IPM::setPose(double yawDeg, double pitchDeg, double rollDeg) {
    params_.yawDeg   = yawDeg;
    params_.pitchDeg = pitchDeg;
    params_.rollDeg  = rollDeg;
    needUpdate_ = true;
}

void IPM::setHeight(double H_cam) {
    params_.H_cam = H_cam;
    needUpdate_ = true;
}

void IPM::setROI(double xMin, double xMax, double yMin, double yMax) {
    params_.xMin = xMin;
    params_.xMax = xMax;
    params_.yMin = yMin;
    params_.yMax = yMax;
    needUpdate_ = true;
}

void IPM::setResolution(double ppm) {
    params_.ppm = ppm;
    needUpdate_ = true;
}

// ----- 计算单应矩阵 -----

void IPM::updateHomography() {
    // 1. 旋转与平移
    Mat R = rotationFromYPR(params_.yawDeg,
                            params_.pitchDeg,
                            params_.rollDeg);   // 世界 -> 相机

    // 相机中心在世界坐标 (0,0,H_cam)
    Mat Cw = (Mat_<double>(3,1) << 0.0, 0.0, params_.H_cam);
    Mat t  = -R * Cw;  // t = -R * C

    // 2. 地面 Z=0 的单应矩阵 H_g2i: ground -> image
    Mat r1 = R.col(0);
    Mat r2 = R.col(1);
    Mat H(3,3,CV_64F);

    hconcat(r1, r2, H);      // [r1 r2]
    hconcat(H, t, H);        // [r1 r2 t]  -> 3x3

    H_g2i_ = params_.K * H;  // K [r1 r2 t]

    // 3. 逆矩阵：图像 -> 地面
    H_i2g_ = H_g2i_.inv();

    needUpdate_ = false;
}

// ----- 主接口：传统 ROI 版本 -----

Mat IPM::apply(const Mat& img) {
    if (img.empty()) {
        return Mat();
    }

    // 参数改变后重新计算单应矩矩阵
    if (needUpdate_) {
        updateHomography();
    }

    // 输出尺寸
    int outWidth  = static_cast<int>((params_.xMax - params_.xMin) * params_.ppm);
    int outHeight = static_cast<int>((params_.yMax - params_.yMin) * params_.ppm);

    if (outWidth <= 0 || outHeight <= 0) {
        throw std::runtime_error("Invalid output size in IPM::apply");
    }

    // ground (X,Y) -> birdview 像素 (u,v)
    // u = (X - xMin) * ppm
    // v = (yMax - Y) * ppm   (前方在图像上方)
    Mat S = (Mat_<double>(3,3) <<
        params_.ppm, 0.0,         -params_.xMin * params_.ppm,
        0.0,        -params_.ppm,  params_.yMax * params_.ppm,
        0.0,         0.0,          1.0);

    // image -> birdview 像素
    Mat H_img2bev = S * H_i2g_;

    Mat bev;
    warpPerspective(img, bev, H_img2bev, Size(outWidth, outHeight));
    return bev;
}

// ----- 新接口：自动使用整张图像的逆透视 -----

Mat IPM::applyFull(const Mat& img) {
    if (img.empty()) {
        return cv::Mat();
    }

    // 参数改变后重新计算单应矩阵
    if (needUpdate_) {
        updateHomography();
    }

    const int W = img.cols;
    const int H = img.rows;

    // 1. 原图四个角的像素坐标
    std::vector<cv::Point2f> imgPts = {
        cv::Point2f(0.0f,                     0.0f),
        cv::Point2f(static_cast<float>(W - 1), 0.0f),
        cv::Point2f(static_cast<float>(W - 1), static_cast<float>(H - 1)),
        cv::Point2f(0.0f,                     static_cast<float>(H - 1))
    };

    // 2. 用 H_i2g_ 将像素投到地面坐标 (X,Y)
    std::vector<cv::Point2f> groundPts;
    groundPts.reserve(4);
    for (auto& p : imgPts) {
        cv::Mat uv1 = (cv::Mat_<double>(3,1) << p.x, p.y, 1.0);
        cv::Mat XYZ = H_i2g_ * uv1;
        double X = XYZ.at<double>(0,0) / XYZ.at<double>(2,0);
        double Y = XYZ.at<double>(1,0) / XYZ.at<double>(2,0);
        groundPts.emplace_back(static_cast<float>(X), static_cast<float>(Y));
    }

    // 3. 自动计算地面 ROI
    double xMin = groundPts[0].x, xMax = groundPts[0].x;
    double yMin = groundPts[0].y, yMax = groundPts[0].y;
    for (int i = 1; i < 4; ++i) {
        xMin = std::min<double>(xMin, groundPts[i].x);
        xMax = std::max<double>(xMax, groundPts[i].x);
        yMin = std::min<double>(yMin, groundPts[i].y);
        yMax = std::max<double>(yMax, groundPts[i].y);
    }

    // 给一点 padding，避免边缘被裁掉
    const double pad = 0.1; // meter
    xMin -= pad; xMax += pad;
    yMin -= pad; yMax += pad;

    // 4. ppm：尽量让输出宽、高和原图差不多
    double ppmX = W / (xMax - xMin);
    double ppmY = H / (yMax - yMin);
    double ppm  = std::min(ppmX, ppmY);

    int outWidth  = static_cast<int>((xMax - xMin) * ppm);
    int outHeight = static_cast<int>((yMax - yMin) * ppm);

    if (outWidth <= 0 || outHeight <= 0) {
        throw std::runtime_error("Invalid output size in IPM::applyFull");
    }

    // 5. ground(X,Y) -> birdview 像素(u,v)
    //   u = (X - xMin) * ppm
    //   v = (yMax - Y) * ppm    (前方在图像上方)
    cv::Mat S = (cv::Mat_<double>(3,3) <<
        ppm, 0.0,      -xMin * ppm,
        0.0, -ppm,      yMax * ppm,
        0.0, 0.0,       1.0);

    // 6. image -> birdview 像素的整体单应矩阵
    cv::Mat H_img2bev = S * H_i2g_;

    cv::Mat bev;
    // ✅ 正确调用：第三个参数是单应矩阵，第四个参数是输出尺寸
    cv::warpPerspective(img, bev, H_img2bev, cv::Size(outWidth, outHeight));

    return bev;
}

// ----- 新增：获取最终用于 warpPerspective 的单应矩阵 -----

cv::Mat IPM::getH_img2bev() {
    // 确保当前姿态下的 H_i2g_ 已经更新
    if (needUpdate_) {
        updateHomography();
    }

    // 和 apply() 中完全一致的 S（使用 params_ 的 ROI + ppm）
    // ground (X,Y) -> birdview 像素 (u,v)
    // u = (X - xMin) * ppm
    // v = (yMax - Y) * ppm
    cv::Mat S = (cv::Mat_<double>(3,3) <<
        params_.ppm, 0.0,          -params_.xMin * params_.ppm,
        0.0,        -params_.ppm,   params_.yMax * params_.ppm,
        0.0,         0.0,           1.0
    );

    cv::Mat H_img2bev = S * H_i2g_;
    return H_img2bev.clone();
}
