#ifndef DATA_TYPE
#define DATA_TYPE

#include <vector>
#include <opencv2/opencv.hpp>
#include "config.h"

constexpr int TargetResolutionX = 240;
constexpr int TargetResolutionY = 240;

/*透视变换参数*/

//透视变换后输出图像大小为：650*380
const int outWidth  = 650;
const int outHeight = 380;
// 白色判定阈值（可根据需求调节）
static const int WHITE_THRESH = 185;   // 原 white_thresh
static const int DIFF_THRESH  = 30;    // 原 diff_thresh

/*透视变换参数*/


struct CmdVel
{
    double speed = 0.0;
    double turnRadium = 0.0;
};

struct Linee{
    int nums = 0;
    std::vector<double> x;
    std::vector<double> y;
};

struct ZhuiTong{
    double x1,y1;
    double x2,y2;
};

struct AllData{
    cv::Mat image;  //裸图像 (600 * 480)
};


#endif