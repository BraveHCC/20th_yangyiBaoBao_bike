#ifndef CONTROLLER_INTERFACE
#define CONTROLLER_INTERFACE

#include <string>
#include "car_robot/yaml_reader.h"

class CarObject; // 前置声明，避免循环依赖

// 规划器,
class IController{
    protected:
        CarObject* thisCar_;
    public:
        IController(CarObject* thisCar):thisCar_(thisCar){}
        int Init(SimpleYAML& configYamlFile){
            return Set(configYamlFile);
        }
        virtual int Set(SimpleYAML& configYamlFile) = 0;
        // 做出决策,并进行导航
        virtual void MakeChoice() = 0;
        virtual ~IController() = default;
};

#endif