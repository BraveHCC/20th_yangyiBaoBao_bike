#pragma once

#include <opencv2/opencv.hpp>
#include <chrono>
#include "data_type.h"
#include "my_log.h"
//透视变换矩阵  640*480
// H_img2bev (image -> birdview) =
// [0.1182383222918962, 0.7256809434451763, -135.8808940527776;
//  0, 1.038522614602803, -205.6968545364136;
//  0, 0.002232864441369773, -0.2998880615184224]


inline void Compression(const cv::Mat& in,cv::Mat& out ){
    // 压缩代码
}

/*  透视变换    */
inline void PerspectiveProjection(const cv::Mat& in, cv::Mat& out)
{
    if (in.empty()) {
        LOG_ERROR("PerspectiveProjection","Input image is empty!");
        return;
    }

    // ====== 1. 你的透视矩阵（image -> birdview）======
    cv::Mat H = (cv::Mat_<double>(3,3) <<
        0.1182383222918962,      0.7256809434451763,     -135.8808940527776,
        0.0,                     1.038522614602803,      -205.6968545364136,
        0.0,                     0.002232864441369773,   -0.2998880615184224
    );

    // ====== 2. 输出尺寸 —— 必须设置，否则 warpPerspective 无法生成输出 ======
    // 你原先 IPM 设置： xMin=-5, xMax=5, yMin=1.15, yMax=7  ppm=65
    // 宽度 = (xMax - xMin) * ppm = 10 * 65 = 650
    // 高度 = (yMax - yMin) * ppm = 5.85 * 65 = 380.25 ≈ 380
    // int outWidth  = 650;
    // int outHeight = 380;

    // ====== 3. 进行透视变换 ======
    cv::warpPerspective(in, out, H, cv::Size(outWidth, outHeight));
}


inline bool IsWhite(const cv::Mat& map, int x, int y)
{
    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows) {
        return false;
    }

    const cv::Vec3b& bgr = map.at<cv::Vec3b>(y, x);

    int b = bgr[0];
    int g = bgr[1];
    int r = bgr[2];

    int maxv = std::max(b, std::max(g, r));
    int minv = std::min(b, std::min(g, r));

    return (maxv >= WHITE_THRESH) && ((maxv - minv) <= DIFF_THRESH);
}


#ifdef RECIEVE_REAL_CAMERA
inline bool IsWhitee(const cv::Mat& map, int x, int y)
{
    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows) {
        return false;
    }

    auto pixel = map.at<uchar>(y, x);
    return pixel==255;
}
#else
inline bool IsWhitee(const cv::Mat& map, int x, int y)
{
    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows) {
        return false;
    }

    auto pixel = map.at<cv::Vec3b>(y, x);
    return pixel[0] > 125 && pixel[1] > 125 && pixel[2] > 125;
}
#endif

#ifdef RECIEVE_REAL_CAMERA
inline bool IsBlue(const cv::Mat& map, int x, int y)
{
    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows) {
        return false;
    }

    auto pixel = map.at<uchar>(y, x);
    return pixel == 120;
}
#else
inline bool IsBlue(const cv::Mat& map, int x, int y)
{
    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows) {
        return false;
    }

    auto pixel = map.at<cv::Vec3b>(y, x);
    return pixel[0] > 125 && pixel[1] > 125 && pixel[2] > 125;
}
#endif

// inline void SearchLine(const cv::Mat& map, int x, int y, int& outLX, int& outRX){
//     // 向左
//     int count = 1;

//     // for(int i = x-1; i > 0;i--){
//     //     if(!IsWhitee(map,i,y)){
//     //         outLX = i + 1;
//     //         break;
//     //     }
//     // }
//     // // 向右
//     // for(int i = x+1; i < map.cols;i++){
//     //     if(!IsWhitee(map,i,y)){
//     //         outRX = i - 1;
//     //         break;
//     //     }
//     // }
// }
inline double GetTime(){
    return std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline double GetTimeMs() {
    return std::chrono::duration_cast<
        std::chrono::duration<double, std::milli>
    >(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

// 针对局部窗口的白色判定（来自 Python 实验代码）
inline bool IsWhite3(const cv::Mat& map, int x, int y)
{
    // 参数配置（对应 Python 中的配置）
    constexpr int   LINE_HEIGHT      = 2;     // 水平扫描线高度（半高）
    constexpr int   WINDOW_HALF_W    = 2;     // 水平扫描线宽度（半宽）
    constexpr int   EDGE_THRESHOLD   = 25;    // 局部最大差分阈值
    constexpr int   MIN_CHANNEL_VAL  = 125;   // r,g,b 都要大于这个值
    constexpr double PIXEL_ABS_SCALE = 0.2;   // 亮度偏差比例阈值

    // 基本检查
    if (map.empty() || map.type() != CV_8UC3)
        return false;

    // 越界检查
    if (x < 0 || x >= map.cols || y < 0 || y >= map.rows)
        return false;

    const cv::Vec3b& bgr = map.at<cv::Vec3b>(y, x);
    int b = bgr[0];
    int g = bgr[1];
    int r = bgr[2];

    // 计算当前像素亮度（Python 中是 (r+g+b)/3）
    double brightness = (static_cast<int>(r) +
                         static_cast<int>(g) +
                         static_cast<int>(b)) / 3.0;

    // 1) 基本亮度要求（r,g,b 都比较亮）
    if (r <= MIN_CHANNEL_VAL || g <= MIN_CHANNEL_VAL || b <= MIN_CHANNEL_VAL)
        return false;

    // 2) 三个通道都不能偏离亮度太多
    auto within_brightness = [brightness](int v) {
        double diff = std::abs(static_cast<double>(v) - brightness);
        return diff < brightness * PIXEL_ABS_SCALE;
    };
    if (!within_brightness(r) || !within_brightness(g) || !within_brightness(b))
        return false;

    // 3) 计算局部窗口内的最大差分（Python: np.max(np.ptp(box, axis=(0,1)))）
    int y_start = std::max(y - LINE_HEIGHT, 0);
    int y_end   = std::min(y + LINE_HEIGHT + 1, map.rows);
    int x_start = std::max(x - WINDOW_HALF_W, 0);
    int x_end   = std::min(x + WINDOW_HALF_W + 1, map.cols);

    int maxB = 0, maxG = 0, maxR = 0;
    int minB = 255, minG = 255, minR = 255;

    for (int yy = y_start; yy < y_end; ++yy) {
        const cv::Vec3b* rowPtr = map.ptr<cv::Vec3b>(yy);
        for (int xx = x_start; xx < x_end; ++xx) {
            const cv::Vec3b& p = rowPtr[xx];
            int pb = p[0];
            int pg = p[1];
            int pr = p[2];

            if (pb > maxB) maxB = pb;
            if (pg > maxG) maxG = pg;
            if (pr > maxR) maxR = pr;

            if (pb < minB) minB = pb;
            if (pg < minG) minG = pg;
            if (pr < minR) minR = pr;
        }
    }

    int diffB = maxB - minB;
    int diffG = maxG - minG;
    int diffR = maxR - minR;

    int max_diff = std::max(diffB, std::max(diffG, diffR));

    // 4) 根据边缘强度判断是否保留（对应 Python 的 max_diff >= edge_threshold）
    if (max_diff >= EDGE_THRESHOLD)
        return true;
    else
        return false;
}

//...
