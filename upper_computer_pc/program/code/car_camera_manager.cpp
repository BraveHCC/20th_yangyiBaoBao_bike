#include "car_camera_manager.h"

static cv::Mat image = []()->cv::Mat {
    cv::Mat img;
    img = cv::imread("./image.png"); // 替换成你的路径
    
    cv::Mat resized;
    cv::resize(img, resized, cv::Size(600, 480)); // 默认插值 cv::INTER_LINEAR
    return img;
}();

cv::Mat CameraBufferManager::GenerateTestFrame(){
    return image;
}