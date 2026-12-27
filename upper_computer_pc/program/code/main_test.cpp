#include "config.h"
#include "car_robot/IPM.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <string>
#include <cstdlib>   // std::getenv
#include <chrono>
#include <ctime>
#include <sstream>
#include <iomanip>
#include "videofile_camera.h"
#include "debug_visualization.h"

#ifndef _WIN32
#include <csignal>
#endif

std::unique_ptr<DebugDrawManager> g_debug_draw_manager = nullptr;
std::atomic<bool> image_thread_running(true);
std::atomic<bool> threads_running(true);

#include <thread>
#include <chrono>
#include <random>
#include <atomic>

#if __has_include(<filesystem>)
  #include <filesystem>
  namespace fs = std::filesystem;
#endif

// 判断是否有显示环境（X11 或本地 GUI）
static bool hasDisplay() {
#ifdef _WIN32
    return true;
#else
    const char* d = std::getenv("DISPLAY");
    return d && d[0] != '\0';
#endif
}


/*  透视变换  对240*240图像进行透视变换  */
void PerspectiveProjection(const cv::Mat& in, cv::Mat& out)
{
    // 1. 输入图像缩放到 240x240
    cv::Mat resized;
    cv::resize(in, resized, cv::Size(240, 240));

    // 2. 使用你给的单应矩阵（image -> birdview）
    cv::Mat H = (cv::Mat_<double>(3,3) <<
        -0.986639260020556,        -2.004110996916752,      226.8345323741007,
        -1.937843824800273e-15,    -5.452209660842754,      533.5303186022611,
        -6.534303378917501e-18,    -0.01747173689619732,    1.0
    );

    // 3. 透视变换，输出尺寸 = 240 × 240
    cv::warpPerspective(resized, out, H, cv::Size(240, 240));
}





int main() {
    #ifndef _WIN32
    signal(SIGPIPE, SIG_IGN);
    #endif
    #ifdef DEBUG
    initializeDebugDrawManager();
    DEBUG_START_WEBSERVER(8081);
    #endif
    std::unique_ptr<ICamera> camera = std::make_unique<VideoFileCamera>("./vedio/20251129_150755.mp4");
    cv::Mat map;
    while(true){
        camera->grab();
        map = camera->getFrame();
        //图像处理对map进行处理
        cv::Mat map_dealed;     //处理后的输出

        PerspectiveProjection(map,map_dealed);

        DEBUG_PUBLISH_IMAGE(map_dealed);
        std::this_thread::sleep_for(std::chrono::milliseconds(33));
    }

    return 0;
}
