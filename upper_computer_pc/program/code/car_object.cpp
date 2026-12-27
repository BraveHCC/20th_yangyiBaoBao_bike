#include "car_object.h"
#include <iostream>
#include <random>
#include "car_robot/derived/car_controller.h"
#include "car_robot/derived/screen_car_planner.h"
#include "debug_visualization.h"
#include "myalgorithm.h"
#include "car_robot/my_log.h"
#include "uvc_camera.h"
#include "DepthCameraOpenNI.h"


#include <opencv2/opencv.hpp>
static cv::Mat image = []()->cv::Mat {
    cv::Mat img;
    img = cv::imread("./image.png"); // 替换成你的路径
    
    cv::Mat resized;
    cv::resize(img, resized, cv::Size(600, 480)); // 默认插值 cv::INTER_LINEAR
    return img;
}();

CarObject::CarObject():serialPort("/dev/ttyACM0"){
    buffer = &bufferOrigin;
    controller = std::make_unique<CarController>(this);
    planner = std::make_unique<ScreenCarPlanner>(this);
#ifdef RECIEVE_REAL_CAMERA
    depthCamera = std::make_unique<DepthCameraOpenNI>();
#endif
#ifdef PUBLISH_REAL_CMD
    if (!serialPort.init()) {
        
        LOG_ERROR("CarObject","串口初始化失败！");
        return;
    }
    else{
        LOG_INFO("CarObject","串口初始化成功");
    }
#endif
    
}

int CarObject::Init(const std::string& configFilePath){
    SimpleYAML config;
    if(!config.Load(configFilePath)){
        LOG_ERROR("CarObject::Init", "无法读取文件");
        return 1;
    }
    std::string controllerConfigFilePath;
    if(!config.LoadString("controllerConfigFilePath",controllerConfigFilePath)){
        LOG_ERROR("CarObject::Init", "无法读取controllerConfigFilePath");
        return 2;
    }
    std::string plannerConfigFilePath;
    if(!config.LoadString("plannerConfigFilePath",plannerConfigFilePath)){
        LOG_ERROR("CarObject::Init", "无法读取plannerConfigFilePath");
        return 3;
    }

    if(!config.LoadInt("T",T)){
        LOG_ERROR("CarObject::Init", "无法读取plannerConfigFilePath");
        return 3;
    }

    if(!config.LoadDouble("maxTurnStep", maxTurnStep)){
        LOG_INFO("CarObject::Init", "使用默认maxTurnStep: %f", maxTurnStep);
    }

    if(!config.LoadString("videoPath", videoPath)){
        videoPath = "./vedio/xvxian/edges_output2.mp4";
        LOG_INFO("CarObject::Init", "使用默认videoPath: %s", videoPath.c_str());
    }

    if(!controllerConfig.Load(controllerConfigFilePath)){
        LOG_ERROR("CarObject::Init", "无法加载controllerConfig");
        return 4;
    }
    if(!plannerConfig.Load(plannerConfigFilePath)){
        LOG_ERROR("CarObject::Init", "无法加载plannerConfig");
        return 5;
    }

#ifdef RECIEVE_REAL_CAMERA
    camera = std::make_unique<UvcCamera>();
    depthCamera = std::make_unique<DepthCameraOpenNI>();
#else
    // camera = std::make_unique<UvcCamera>(videoPath); //输入原视频时用这个
    camera = std::make_unique<VideoFileCamera>(videoPath);
#endif
    if(controller->Init(controllerConfig)){
        LOG_ERROR("CarObject::Init", "无法加载controller");
        return 6;
    }
    if(planner->Init(plannerConfig)){
        LOG_ERROR("CarObject::Init", "无法加载planner");
        return 7;
    }
    
    if(!camera->open()){
        LOG_ERROR("CarObject::Init", "无法加载camera");
        return 8;
    }
#ifdef RECIEVE_REAL_CAMERA
    if(!depthCamera->open()){
        LOG_ERROR("CarObject::Init", "无法加载camera");
        return 8;
    }
#endif

#ifdef DEBUG
    DEBUG_BIND_VARIABLE_INT("Car", &imageType);
    DEBUG_BIND_VARIABLE_DOUBLE("Car::maxTurnStep", &maxTurnStep);
#endif

    return 0;
}

cv::Mat FilterWhite3(const cv::Mat& src)
{
    CV_Assert(src.type() == CV_8UC3);

    cv::Mat dst(src.rows, src.cols, src.type());

    for (int y = 0; y < src.rows; ++y)
    {
        const cv::Vec3b* srcRow = src.ptr<cv::Vec3b>(y);
        cv::Vec3b* dstRow = dst.ptr<cv::Vec3b>(y);

        for (int x = 0; x < src.cols; ++x)
        {
            if (IsWhite3(src, x, y)) {
                dstRow[x] = srcRow[x];     // 保留原像素
            } else {
                dstRow[x] = cv::Vec3b(0,0,0); // 替换为黑色
            }
        }
    }

    return dst;
}

void CarObject::Run(){
    int initcode = Init("./my_car_config.yaml");
    // cameraManager.UpdateThreadRun(exit);
    // std::thread camearManagerTheread(&CameraBufferManager::UpdateThreadRun, 
    //     &cameraManager, std::ref(exit));
    
    if(initcode){
        LOG_ERROR("CarObject","初始化错误! 返回代码 : %d", initcode);
        return;
    }
    DEBUG_BIND_VARIABLE_INT("T",&T);
    

    cv::Mat dst;
    
    
    DEBUG_PUBLISH_PROPERTY_VARIBLE();
    while(!exit){
        double oldtime = GetCurrentTime();
        Update();
        controller->MakeChoice();
        // DEBUG_PUBLISH_IMAGE(*buffer);

        // DEBUG_PUBLISH_IMAGE(bufferOrigin);
#ifdef DEBUG
    if(imageType == 0){
        DEBUG_PUBLISH_IMAGE(bufferOrigin);
    }
    else{
        DEBUG_PUBLISH_IMAGE(depthBufferOrigin);
    }
#endif 

        DEBUG_CHANGE_VARIBLE();
        DEBUG_CHANGE_PROPERTY_VARIBLE();
        DEBUG_PUBLISH_VARIBLE();
        // DEBUG_PUBLISH_IMAGE(image);
        double newTime = GetCurrentTime();
        std::this_thread::sleep_for(std::chrono::milliseconds(std::max(T - (int)(newTime - oldtime),0)));
    }
    
}

void CarObject::Abort(){
    exit = true;
}

void CarObject::Update(){
    camera->grab();
    cv::Mat compressioned;
    bufferOrigin = camera->getFrame(1);
#ifdef RECIEVE_REAL_CAMERA
    depthCamera->grab();
    depthBufferOrigin = depthCamera->getFrame(1);
#endif
    
    // bufferOrigin = camera->getFrame();
    // Compression(camera->getFrame(),compressioned);
    // PerspectiveProjection(camera->getFrame(),bufferOrigin);


}

void CarObject::Restart(){

}

void CarObject::SendCmdVel(CmdVel v){
#ifdef PUBLISH_REAL_CMD
    // 限制相邻指令的转向跳变，超出阈值的直接丢弃（保持上一帧角度）
    static bool turnInited = false;
    static double lastTurn = 0.0;

    if(!turnInited){
        lastTurn = v.turnRadium;
        turnInited = true;
    } else {
        double delta = v.turnRadium - lastTurn;
        if(delta > maxTurnStep || delta < -maxTurnStep) {
            // 变化过大，直接使用上一帧角度
            v.turnRadium = lastTurn;
        } else {
            // 变化在允许范围内，正常更新
            lastTurn = v.turnRadium;
        }
    }

    serialPort.send_command(v.turnRadium, v.speed);
#endif
}

void CarObject::OpenCmd(){

}

void CarObject::DebugRun(){
#ifdef DEBUG
    while(!exit){
        if(imageChange){
            imageChange = false;
            // DEBUG_PUBLISH_IMAGE(data.image);
            // std::cout << "hh" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
    }
#endif

    // std::mt19937 rng((unsigned int)std::chrono::steady_clock::now().time_since_epoch().count());
    // std::uniform_int_distribution<int> color_dist(0, 255);

    // cv::Mat frame(480, 600, CV_8UC3);

    // while(!exit){
    //     // 生成随机彩色矩阵
    //     for(int y = 0; y < frame.rows; ++y){
    //         cv::Vec3b* row = frame.ptr<cv::Vec3b>(y);
    //         for(int x = 0; x < frame.cols; ++x){
    //             row[x] = cv::Vec3b(color_dist(rng), color_dist(rng), color_dist(rng));
    //         }
    //     }
    //     DEBUG_PUBLISH_IMAGE(frame);
    //     std::this_thread::sleep_for(std::chrono::milliseconds(30));
    // }
}


