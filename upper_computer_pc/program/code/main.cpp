#include "car_robot/car_object.h"
#include "config.h"
#include "debug_visualization.h"

#ifndef _WIN32
#include <csignal>
#endif



#include <thread>
#include <chrono>
#include <random>
#include <atomic>

std::unique_ptr<DebugDrawManager> g_debug_draw_manager = nullptr;
std::atomic<bool> image_thread_running(true);
std::atomic<bool> threads_running(true);

void DynamicImageThread() {
    const int width = 200;
    const int height = 200;

    std::mt19937 rng((unsigned int)std::chrono::steady_clock::now().time_since_epoch().count());
    std::uniform_int_distribution<int> color_dist(0, 255);

    while (image_thread_running) {
        // 创建一张随机彩色图像
        cv::Mat frame(height, width, CV_8UC3);
        for (int y = 0; y < height; ++y) {
            cv::Vec3b* row = frame.ptr<cv::Vec3b>(y);
            for (int x = 0; x < width; ++x) {
                row[x] = cv::Vec3b(color_dist(rng), color_dist(rng), color_dist(rng));
            }
        }

        // 推送到网页
        DEBUG_PUBLISH_IMAGE(frame);

        std::this_thread::sleep_for(std::chrono::milliseconds(30)); // ~30 FPS
    }
}


void DrawPointsAndLinesThread() {
    std::mt19937 rng((unsigned int)std::chrono::steady_clock::now().time_since_epoch().count());
    std::uniform_int_distribution<int> xdist(0, 199);
    std::uniform_int_distribution<int> ydist(0, 199);
    std::uniform_int_distribution<int> color_dist(0, 255);

    while (threads_running) {
        int x1 = xdist(rng);
        int y1 = ydist(rng);
        int x2 = xdist(rng);
        int y2 = ydist(rng);

        // 随机颜色
        DebugColor color(color_dist(rng), color_dist(rng), color_dist(rng));

        // 绘制点
        DEBUG_DRAW_POINT(x1, y1, 5, color);

        // 绘制线
        DEBUG_DRAW_LINE(x1, y1, x2, y2, 2, color);

        // 打印事件日志示例
        DEBUG_EVENT_MESSAGE("DrawThread",
            "Draw point at (" + std::to_string(x1) + "," + std::to_string(y1) + ")"
            + " and line to (" + std::to_string(x2) + "," + std::to_string(y2) + ")");

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

int main(int argc, char** argv)
{

// main() 最开始：
#ifndef _WIN32
signal(SIGPIPE, SIG_IGN);
#endif

#ifdef DEBUG
    initializeDebugDrawManager();
    DEBUG_START_WEBSERVER(8080);
#endif


    // std::thread camThread(CameraThread);
    // std::thread detThread(DetectionThread);

    // camThread.join();
    // detThread.join();
    // std::thread detThread(UpdateImage);
    
    CarObject mycar;
    mycar.Run();

    // detThread.join();

    // 启动动态图像线程
    // std::thread imageThread(DynamicImageThread);
    // std::thread hh(DrawPointsAndLinesThread);

    // // 模拟主程序运行一段时间
    // std::this_thread::sleep_for(std::chrono::seconds(100));

    // // 停止线程
    // image_thread_running = false;
    // threads_running = false;
    // imageThread.join();
    // hh.join();


#ifdef DEBUG
    DEBUG_STOP_WEBSERVER();
    cleanupDebugDrawManager();
#endif

    return 0; 
}
