#ifndef SCREEN_CAR_PLANNER
#define SCREEN_CAR_PLANNER

#include "car_robot/route_planner_interface.h"
#include "data_type.h"
#include <vector>
#include <chrono>

struct Line;
struct LineBuffer;
struct LineManager;
struct LinearFunction{
    double b;
    double k;
    double zhongxinx;
    double zhongxiny;
    int pointNum;
    double yDisTance; // 点组形成的包围盒的垂直长度 (相似算法的重要变量)
};

#define PaoDaos 6 // 跑道线的数量

class SqaureCorsor{
    private:
        int length;
    public:
    SqaureCorsor(){

    }

};

class ScreenCarPlanner : public IRoutePlanner{
    public:
        ScreenCarPlanner(CarObject* thisCar);
        virtual int Set(SimpleYAML& config) override;
        virtual CmdVel Navigate(unsigned int mode) override;
        int maxSearch;                      // 参数 : 底层搜寻线的最大范围(小于边界)
        int hengTor;                        // 参数 : 横向判断容忍度(像素单位)
        int maxLayerSearch;                 // 参数 : 上层搜索范围
        int gujiLength;                     // 参数 : 只有单侧检查到时另一侧估计长度(估计可以超出屏幕范围)
        double chunZhuiZongAngleQiangDu;    // 参数 : 纯追踪角速度强度(线性公式的系数)
        double commonSpeed;                 // 参数 : 一般行驶速度（兼容老配置）
        double speedBetweenLines;           // 参数 : 双线巡线速度
        double speedLeftLine;               // 参数 : 左单线巡线速度
        double speedRightLine;              // 参数 : 右单线巡线速度
        int extraLines;                     // 参数 : 额外射线
        int intervalRay;                    // 参数 : 分隔射线的距离量
        int rayStep = 1;                    // 参数 : 线的掠过值
        double xOffsetToAngel;              // 参数 : 像素转转弯系数
        int ZhuiTongSaoMiaoKuangStartX;     // 参数 : 锥桶扫描框X开始位置
        int ZhuiTongSaoMiaoKuangStartY;     // 参数 : 锥桶扫描框Y开始位置
        int ZhuiTongSaoMiaoKuangEndX;       // 参数 : 锥桶扫描框X结束位置
        int ZhuiTongSaoMiaoKuangEndY;       // 参数 : 锥桶扫描框Y结束位置
        int BufferResolutionX;              // 参数 : 分辨率X
        int BufferResolutionY;              // 参数 : 分辨率Y
        double coneAvoidanceKeepTime = 5; // 参数 : 锥桶避障保持时间(秒)

        // double tichuScale;                  // 参数 : y剔除阈值(相对于上边界)
        // int minLinePerRegisterLine;         // 参数 : 每个拟合线所具有的最小包含点数
        // double minLineSameAngle;            // 参数 : 判定相同线的斜率角度差阈值,单位为度
        // double minZhongXingSameKAngle;      // 参数 : 判定相同线的重心连线斜率和两条线的斜率角度差的差阈值,单位为度
        // double maxadjacentLinesDistance;    // 参数 : 相邻两线距离的最大值
        int currentChannel = 0;             // 跑道相对量

        // 打角平滑参数（规划器内配置）
        double navigateMaxTurnStep = 0.25;

        // 是否对断续虚线做插值补全（默认为关闭，不补齐虚线）
        bool enableGapInterpolation = false;


        bool isLeftLineFounded = false;
        LinearFunction foundedLeftLine;     // 找到的左边的线
        bool isRightLineFounded = false;
        LinearFunction foundedRightLine;    // 找到的右边的线

        CmdVel xunXianPid;
        LineManager* lineManager;
        double xunXianTurn = 0.0;      //单位为像素
        int singleLineOffset = 70;     // 参数 : 单线巡线时的偏移量
        unsigned int lastMode = 999;   // 记录上一次的模式，用于打印切换日志
        
        // 暴露给 Controller 判断线状态
        bool IsLeftLineFound() const;
        bool IsRightLineFound() const;

        // 检查蓝色锥桶位置: 0-无, 1-左, 2-中, 3-右
        int CheckBlueCone();

        ~ScreenCarPlanner();
    private:
        std::chrono::steady_clock::time_point lastConeTime;
        int lastConePos = 0;
        int consecutiveConeFrames = 0;
        int consecutiveNoConeFrames = 0;
        bool isAvoidingCone = false;
        std::chrono::steady_clock::time_point avoidanceStartTime;
};

#endif