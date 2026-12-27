#ifndef ROUTE_PLANNER_INTERFACE
#define ROUTE_PLANNER_INTERFACE

#include <string>
#include "car_robot/data_type.h"
#include "car_robot/yaml_reader.h"
#include "car_robot/my_log.h"

constexpr int WALK_BETWEEN_LINES = 0;
constexpr int WALK_LEFT_LINE = 1;
constexpr int WALK_RIGHT_LINE = 2;

class CarObject;

// 导航器根据引导线和障碍物计算出速度指令
class IRoutePlanner{
    protected:
        CarObject* thisCar_;
    public:
        IRoutePlanner(CarObject* thisCar):thisCar_(thisCar){}
        int Init(SimpleYAML& config){
            return Set(config);
        }   
        virtual int Set(SimpleYAML& config) = 0;
        virtual CmdVel Navigate(unsigned int mode) = 0;
        virtual ~IRoutePlanner() = default;
};

#endif