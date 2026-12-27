#ifndef CAR_CONTROLLER
#define CAR_CONTROLLER

#include <memory>
#include <atomic>
#include <thread>
#include "car_robot/controller_interface.h"
#include "car_robot/route_planner_interface.h"

enum class Stage{
    START_STOP,
    WALK,
    THROUGH_DECELERATION_STRIP,
    STOP_ON_ZEBRA_CROSSING,
    CHANGE_WAY,
    THROUGH_STOP_STRIP,
    FINAL_STOP,
    IDLE
};



enum class ChangeWayNavigationStage{

};

class CarController : public IController{
    private:
        Stage stage = Stage::IDLE;
        IRoutePlanner* planner;
        bool isChange = true;
        double lastTime = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now().time_since_epoch()).count();
    private: // 开局停车
        double startStopCountTime = 0.0;
    private: // 过减速带
        bool CheckingIsStrip();
        bool CheckingIsOverStrip();
    private: // 过斑马线
        double StopOnCrossingCountTime = 0.0;
        double checkCountTime = 0.0;
        const double checkInterval = 1.0;
        int turn = 0;
        int oldturn = 0;
        // 转向标志检测区域（像素坐标，基于预处理后的缓冲区）
        int TurnSignROIStart_col = 200;
        int TurnSignROIStart_row = 200;
        int TurnSignROIEnd_col   = 440;
        int TurnSignROIEnd_row   = 440;
        bool CheckZebraCRossing();
        void Getturn();
    private: // 过停车线
        bool CheckCloseStopLine();
        bool CheckOverStopLine();
    public:
        CarController(CarObject* thisCar);
        virtual int Set(SimpleYAML& config) override;
        virtual void MakeChoice() override;
        void ChangeState(Stage v);
    public:
        int ZhuiTongDistance = 30;                  // 参数,锥桶检测线距离
        double ZhuiTongBiLi = 0.3;                     // 参数,锥桶检测像素阈值比例
        int ZhuiTongWidth = 30;                     // 参数,锥桶检测线半宽度
        
        int CheckZhuiTong(const cv::Mat& map);
        void AsynBiZhang(int turnMode);
        std::atomic<bool> isTurning = false;
        std::unique_ptr<std::thread> turnThread; 
};

#endif