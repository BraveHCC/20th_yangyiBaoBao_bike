#pragma once

#include <opencv2/opencv.hpp>
#include <mutex>
#include <atomic>
#include <condition_variable>

class CameraBufferManager {
public:
    CameraBufferManager(int width = 600, int height = 480)
        : resolutionX_(width), resolutionY_(height)
    {
        bufferA = cv::Mat(resolutionY_, resolutionX_, CV_8UC3);
        bufferB = cv::Mat(resolutionY_, resolutionX_, CV_8UC3);
    }

    // 初始化摄像头或第一帧
    void Init() {
        current.store(false);
        isLoad.store(false);
    }

    // 更新摄像头图像线程执行此函数
    void UpdateThreadRun(std::atomic<bool>& exitV) {
        cv::Mat frame;

        while (!exitV) {
            // 此处替换为真实摄像头读取，例如 cv::VideoCapture
            // frame = GenerateTestFrame();  // 你自己的生产来源

            cv::Mat& writeBuffer = current.load() ? bufferB : bufferA;
            // frame.copyTo(writeBuffer);
            writeBuffer = GenerateTestFrame();

            // 标记数据已更新
            {
                std::lock_guard<std::mutex> lk(mtx_);
                isLoad.store(true);
            }
            cv_.notify_one();  // 通知等待线程

            // 切换缓冲
            current.store(!current.load());
        }
    }

    // 获取最新的稳定图像（阻塞直到有新数据）
    cv::Mat* WaitAndGetBuffer() {
        std::unique_lock<std::mutex> lk(mtx_);

        // 阻塞等待新帧
        cv_.wait(lk, [&] { return isLoad.load(); });

        isLoad.store(false);

        // 返回当前可读缓冲
        return current.load() ? &bufferA : &bufferB;
    }

    // 立即获取当前读缓冲（非阻塞）
    cv::Mat* GetBuffer() {
        return current.load() ? &bufferA : &bufferB;
    }

private:
    // 测试函数：生成一张图像
    // cv::Mat GenerateTestFrame() {
    //     // cv::Mat img(resolutionY_, resolutionX_, CV_8UC3);
    //     // img = cv::Scalar(rand() % 256, rand() % 256, rand() % 256);
    //     // return img;
    // }

    cv::Mat GenerateTestFrame();

private:
    int resolutionX_;
    int resolutionY_;

    cv::Mat bufferA;  // 读
    cv::Mat bufferB;  // 写，随后交换

    std::atomic<bool> current;  // false = A write, true = B write
    std::atomic<bool> isLoad;   // 是否有新帧

    std::mutex mtx_;
    std::condition_variable cv_;
};
