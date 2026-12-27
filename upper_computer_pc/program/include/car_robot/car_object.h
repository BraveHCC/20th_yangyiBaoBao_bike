#ifndef CAR_PKG_CAROBJECT_H
#define CAR_PKG_CAROBJECT_H

#include <memory>
#include <string>
#include <iostream>
#include <atomic>
#include "config.h"
#include "car_robot/controller_interface.h"
#include "car_robot/route_planner_interface.h"
#include "car_robot/data_type.h"
#include "car_robot/yaml_reader.h"
#include "car_robot/car_camera_manager.h"
#include "videofile_camera.h"
#include "serial_port.h"

class CarObject
{
    public:
        int T = 33;      // 参数周期
        double maxTurnStep = 0.25; // 相邻指令最大允许转向变化
        std::string videoPath;     // 视频输入路径（文件模式）
    private: // time
        double lastTime = 0.0;
    public:
        double inline GetCurrentTime(){
            return std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }
        
    private:
        std::atomic<bool> exit = false;
        CameraBufferManager cameraManager;
    private: // update
        void Update();
    private: // debug
        void Restart();
    private: // config
        SimpleYAML controllerConfig;
        SimpleYAML plannerConfig;
        cv::Mat bufferOrigin;
        cv::Mat depthBufferOrigin;
    public:
        const cv::Mat* buffer;
        std::unique_ptr<IController> controller;
        std::unique_ptr<IRoutePlanner> planner;
        CarObject();
        int Init(const std::string& configFilePath);
        void Run();
        void Abort();
        void SendCmdVel(CmdVel v = {});
    public: // debug
        void OpenCmd(); // 开启命令行
        void DebugRun();    // 多线程debug
        std::atomic<bool> imageChange = false;
    public:
        std::unique_ptr<ICamera> camera;
#ifdef RECIEVE_REAL_CAMERA
        std::unique_ptr<ICamera> depthCamera;
#endif
    public:
        SerialPort serialPort;
#ifdef DEBUG
        int imageType = 0;
#endif

};

#endif  // CAR_PKG_CAROBJECT_H