// #define DEBUG
#include "config.h"
#include "car_robot/derived/screen_car_planner.h"
#include "car_object.h"
#include <opencv4/opencv2/opencv.hpp>
#include <cmath>
#include <algorithm>
#include "debug_visualization.h"
#include "data_type.h"
#include "myalgorithm.h"
#include "debug_visualization.h"



struct Line{
    int strat = 0;
    std::vector<int> layers;
    std::vector<int> ys;
    
};

struct LineFunction{
    bool isY = false;
    double k = 0.0;
    double b = 0.0;
    void Cal(const Line& line){
        const size_t n = line.layers.size();
        if (n < 2 || line.ys.size() != n)
            return;

        double sum_x  = 0.0;
        double sum_y  = 0.0;
        double sum_xx = 0.0;
        double sum_xy = 0.0;

        for (size_t i = 0; i < n; ++i) {
            double x = static_cast<double>(line.layers[i]);
            double y = static_cast<double>(line.ys[i]);

            sum_x  += x;
            sum_y  += y;
            sum_xx += x * x;
            sum_xy += x * y;
        }

        double denom = n * sum_xx - sum_x * sum_x;
        if (std::fabs(denom) < 1e-12)
            return;  // x 全相同，无法拟合

        k = (n * sum_xy - sum_x * sum_y) / denom;
        b = (sum_y - k * sum_x) / n;

    }
    LineFunction(){

    }
    LineFunction(const Line& line){     // 拦截
        Cal(line);
    }
    double projectPointToLine(double x, double y,double& outX, double& outY){
        double eps = 1.0;
         // 点到直线距离
        double dist = std::fabs(k * x - y + b) / std::sqrt(k * k + 1.0);

        // 如果足够接近，直接返回原点
        if (dist <= eps) {
            outX = x;
            outY = y;
            return dist;
        }

        // 垂足坐标
        double denom = 1.0 + k * k;
        outX = (x + k * (y - b)) / denom;
        outY = k * outX + b;

        return dist;
    }

    
};

static int LineBufferLayers = 15;           // 参数 : 历史帧数

struct LineBuffer{
    std::vector<Line> buffer;
    int current = 0;
    int cpacity = 0;
    LineBuffer(){
        buffer = std::vector<Line>(LineBufferLayers);
    }
    void PushLine(const Line& line) {
        buffer[current] = line;
        current = (current + 1) % LineBufferLayers;
        if (cpacity < LineBufferLayers) {
            ++cpacity;
        }
    }
    Line CalHistoryLine(){
        Line result;

        // 有效历史数量
        int n = std::min(cpacity, (int)buffer.size());
        if (n <= 0) {
            // 没有历史记录，返回默认值
            return result;
        }

        // 1. 先找出历史中最长的 layers 长度，并累加 strat
        int maxLen = 0;
        long long sumStrat = 0;

        for (int i = 0; i < n; ++i) {
            // 从最新到最旧遍历 cpacity 条记录
            int idx = (current - 1 - i + LineBufferLayers) % LineBufferLayers;
            const Line& ln = buffer[idx];
            sumStrat += ln.strat;
            if ((int)ln.layers.size() > maxLen) {
                maxLen = (int)ln.layers.size();
            }
        }

        // 平均 strat
        result.strat = static_cast<int>(std::round((double)sumStrat / n));
        if (maxLen == 0) {
            // 所有历史都没有采样点
            return result;
        }

        // 2. 对每个采样点位置做平均（按 index 对齐）
        std::vector<long long> sumX(maxLen, 0);
        std::vector<int> cntX(maxLen, 0);

        for (int i = 0; i < n; ++i) {
            int idx = (current - 1 - i + LineBufferLayers) % LineBufferLayers;
            const Line& ln = buffer[idx];
            int len = (int)ln.layers.size();
            for (int j = 0; j < len; ++j) {
                sumX[j] += ln.layers[j];
                cntX[j] += 1;
            }
        }

        result.layers.resize(maxLen, 0);
        for (int j = 0; j < maxLen; ++j) {
            if (cntX[j] > 0) {
                result.layers[j] = static_cast<int>(
                    std::round((double)sumX[j] / cntX[j])
                );
            } else {
                // 某些较新的线比旧线更短时，这里可以保持 0 或者延用前一个值
                // 这里简单设为 0，如果你有更合适的策略可以自行替换
                result.layers[j] = 0;
            }
        }

        return result;

    }
 

};

static int LayerStep = 15;                               // 参数 : 爬线步长
static int buttomSupportWidthDefault = 70;              // 参数 : 跑道底部可能里中心出现的位置 
static int buttomSupportWidthSearchAreaDefault = 15;    // 参数 : 跑道底部搜索范围
static double timeFactor = 0.8;                         // 参数 : 时间(缓存)因素
static int PaoDaoWidth = 147;                            // 参数 : 跑道距离
static int upperSupportWidth = 15;                      // 参数 : 跑道上层搜索范围
static int lineWidth = 9;                               // 参数 : 跑道线的宽度
static bool enableGapInterpolation = false;             // 参数 : 是否对断续虚线做插值补全，默认关闭

inline void SearchLine(const cv::Mat& map, int x, int y, int& outLX, int& outRX) {
    int count = 1;          // 已访问的像素计数（包括中心点）
    outLX = x;              // 初始化左右边界
    outRX = x;


    while (count < lineWidth) {
        bool moved = false;

        // 向左尝试
        if (outLX >= 0 && IsWhitee(map, outLX, y)) {
            outLX--;
            count++;
            moved = true;
            if (count >= lineWidth) break;
        }

        // 向右尝试
        if (outRX < map.cols && IsWhitee(map, outRX, y)) {
            outRX++;
            count++;
            moved = true;
            if (count >= lineWidth) break;
        }

        // 如果左右都不能扩展，则退出
        if (!moved) break;
    }
}

struct LineManager{
    LineBuffer lineChahe1;
    LineBuffer lineChahe2;
    LineBuffer* leftLine = nullptr;
    LineBuffer* rightLine = nullptr;
    Line newLineL;
    Line newLineR;
    Line zhongXian;
    LineManager(){   
        leftLine = &lineChahe1;
        rightLine = &lineChahe2; 
    }

    // 缓存插值
    inline int interpolation(int layer, int x,const Line& line){
        return line.strat <= layer 
                && (line.strat + line.layers.size()) > layer? 
                line.layers[layer - line.strat] * timeFactor + x * (1 - timeFactor):
                x;
    }

    void Trive(const cv::Mat& map){
        newLineL.layers.clear();
        newLineR.layers.clear();
        newLineL.strat = 0;
        newLineR.strat = 0;

        int lastFindLayer = -1;              // 上一次找到的层
        int buXianDistance = PaoDaoWidth;    // 用来动态补线的参数


        Line historyLeftLine = leftLine->CalHistoryLine();
        Line historyRightLine = rightLine->CalHistoryLine();

        

        int currentL,currentR;
        // step 1 : 底部搜寻,设置种子(起点)
        int layer = 0;
        int center = map.cols / 2;
        int isButtomFind = false;
        
        // 新增：丢线计数器
        int lostCount = 0;
        const int maxLostCount = 10; // 允许最大连续丢失层数（可根据虚线间隔调整）

        for(;;layer++){
            int y = (map.rows - 1 - LayerStep / 2) - LayerStep * layer;     // 所在层的y值
            if(y < 0) break;
            int searchWidth = isButtomFind ? upperSupportWidth : buttomSupportWidthSearchAreaDefault;
            // 左侧区域扫描
            int LayerSupportLCenter 
                = isButtomFind ? interpolation(layer,currentL, historyLeftLine)
                    : interpolation(layer,center - PaoDaoWidth / 2, historyLeftLine);
                 
            DEBUG_DRAW_LINE(LayerSupportLCenter-searchWidth,y,
                LayerSupportLCenter+searchWidth,y,1,DebugColor(255,255,0));
            DEBUG_DRAW_POINT(LayerSupportLCenter,y,3,DebugColor(255,0,0));
            bool flagL = false;
            int outLL,outLR;
            for(int i = 0; i < searchWidth; i++){
                if(IsWhitee(map,LayerSupportLCenter - i,y)){
                    flagL = true;
                    SearchLine(map,LayerSupportLCenter - i,y,outLL,outLR);
                    break;
                }
                if(IsWhitee(map,LayerSupportLCenter + i,y)){
                    flagL = true;
                    SearchLine(map,LayerSupportLCenter + i,y,outLL,outLR);
                    break;
                }
            }
            // 右侧区域扫描
            int LayerSupportRCenter 
                = isButtomFind ? interpolation(layer,currentR, historyRightLine)
                    : interpolation(layer,center + PaoDaoWidth / 2, historyRightLine);
           
            DEBUG_DRAW_LINE(LayerSupportRCenter-searchWidth,y,
                LayerSupportRCenter+searchWidth,y,1,DebugColor(255,255,0));
            DEBUG_DRAW_POINT(LayerSupportRCenter,y,2,DebugColor(255,0,0));
            bool flagR = false;
            int outRL,outRR;
            for(int i = 0; i < searchWidth; i++){
                if(IsWhitee(map,LayerSupportRCenter - i,y)){
                    flagR = true;
                    SearchLine(map,LayerSupportRCenter - i,y,outRL,outRR);
                    break;
                }
                if(IsWhitee(map,LayerSupportRCenter + i,y)){
                    flagR = true;
                    SearchLine(map,LayerSupportRCenter + i,y,outRL,outRR);
                    break;
                }
            }
            
            if(!flagR && !flagL){
                // 如果底部还没找到起点就丢线，直接退出
                if(!isButtomFind) 
                    break;
                
                // 核心修改：允许中间断开，保持上一层的值继续往上搜
                lostCount++;
                if(lostCount > maxLostCount) break;

                // 在断开处，保持 currentL 和 currentR 不变（沿用上一层的值），
                // 这样视觉上会把虚线连成直线，且不会破坏 layers 的索引对齐
            }
            else{
                lostCount = 0; // 重新找到线，重置计数器

                if(!isButtomFind){
                    newLineL.strat = layer;
                    newLineR.strat = layer;
                    isButtomFind = true;
                }
    
                if(flagR && flagL){
                    currentL = (outLL+outLR) / 2;
                    currentR = (outRL+outRR) / 2;
                    buXianDistance = std::min(currentR - currentL,PaoDaoWidth);
                    DEBUG_DRAW_LINE(outLL,y,outLR,y,2,DebugColor(0,255,0));
                    DEBUG_DRAW_POINT(currentL,y,3,DebugColor(0,255,255));
                    DEBUG_DRAW_LINE(outRL,y,outRR,y,2,DebugColor(0,255,0));
                    DEBUG_DRAW_POINT(currentR,y,3,DebugColor(0,255,255));
                }
                else if(flagL){ // 补右线
                    currentL = (outLL+outLR) / 2;
                    currentR = currentL + buXianDistance;
                    DEBUG_DRAW_LINE(outLL,y,outLR,y,2,DebugColor(0,255,0));
                    DEBUG_DRAW_POINT(currentL,y,5,DebugColor(0,255,255));
                    DEBUG_DRAW_POINT(currentR,y,5,DebugColor(255,0,255));
                }
                else if(flagR){ // 补左线
                    currentR = (outRL+outRR) / 2;
                    currentL =  currentR - buXianDistance;
                    DEBUG_DRAW_LINE(outRL,y,outRR,y,2,DebugColor(0,255,0));
                    DEBUG_DRAW_POINT(currentL,y,5,DebugColor(255,0,255));
                    DEBUG_DRAW_POINT(currentR,y,5,DebugColor(0,255,255));
                }

                // --- 删除或注释掉这段旧的插值逻辑，因为我们现在用“保持策略” ---
                /*
                if(enableGapInterpolation && lastFindLayer!=-1){
                    int itor = layer - lastFindLayer;
                    if(itor > 1){
                        // ...
                    }
                }
                */
                
                lastFindLayer = layer;
                // 注意：这里不需要 push，因为下面统一 push
            }

            // 只要找到了底部起点，无论当前层是否丢线（在容忍范围内），都推入数据
            // 丢线时推入的是上一层的 currentL/R，相当于“零阶保持”
            if(isButtomFind){
                newLineL.layers.push_back(currentL);
                newLineL.ys.push_back(y);
                newLineR.layers.push_back(currentR);
                newLineR.ys.push_back(y);
            }
        }

        leftLine->PushLine(newLineL);
        rightLine->PushLine(newLineR);


    }
        

    Line CalZhongXian(){
        Line result;
        if(!newLineL.layers.empty()){
            result.strat = newLineL.strat;
            for(int i = 0; i < newLineL.layers.size(); i++){
                int zhong = (newLineL.layers[i] + newLineR.layers[i])/2;
                result.layers.push_back(zhong);
            }
        }
        return result;
    }
    
    
   
    
};

// static constexpr int ScreenWidth = TargetResolutionX;
// static constexpr int ScreenHeight = TargetResolutionY;
static constexpr int numLayer = 8;

ScreenCarPlanner::ScreenCarPlanner(CarObject* thisCar):IRoutePlanner(thisCar){}

int ScreenCarPlanner::Set(SimpleYAML& config){
    
    if(!config.LoadInt("maxSearch",maxSearch)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load maxSearch!");
        return false;
    }
    if(!config.LoadInt("hengTor", hengTor)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load hengTor!");
        return false;
    }
    if(!config.LoadInt("maxLayerSearch", maxLayerSearch)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load maxLayerSearch!");
        return false;
    }
    if(!config.LoadInt("gujiLength", gujiLength)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load gujiLength!");
        return false;
    }
    if(!config.LoadDouble("chunZhuiZongAngleQiangDu", chunZhuiZongAngleQiangDu)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load chunZhuiZongAngleQiangDu!");
        return false;
    }
    if(!config.LoadDouble("commonSpeed", commonSpeed)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load commonSpeed!");
        return false;
    }
    // 模式速度：若未配置则回退为 commonSpeed
    if(!config.LoadDouble("speedBetweenLines", speedBetweenLines)){
        speedBetweenLines = commonSpeed;
    }
    if(!config.LoadDouble("speedLeftLine", speedLeftLine)){
        speedLeftLine = commonSpeed;
    }
    if(!config.LoadDouble("speedRightLine", speedRightLine)){
        speedRightLine = commonSpeed;
    }
    if(!config.LoadInt("extraLines", extraLines)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load extraLines!");
        return false;
    }
    if(!config.LoadInt("intervalRay", intervalRay)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load intervalRay!");
        return false;
    }
    if(!config.LoadInt("rayStep", rayStep)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load rayStep!");
        return false;
    }
    if(!config.LoadDouble("xOffsetToAngel", xOffsetToAngel)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load xOffsetToAngel!");
        return false;
    }
    
    if(!config.LoadInt("singleLineOffset", singleLineOffset)){
        singleLineOffset = PaoDaoWidth / 2;
    }

    if(!config.LoadInt("ZhuiTongSaoMiaoKuangStartX", ZhuiTongSaoMiaoKuangStartX)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load ZhuiTongSaoMiaoKuangStartX!");
        return false;
    }

    if(!config.LoadInt("ZhuiTongSaoMiaoKuangStartY", ZhuiTongSaoMiaoKuangStartY)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load ZhuiTongSaoMiaoKuangStartY!");
        return false;
    }

    if(!config.LoadInt("ZhuiTongSaoMiaoKuangEndX", ZhuiTongSaoMiaoKuangEndX)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load ZhuiTongSaoMiaoKuangEndX!");
        return false;
    }

    if(!config.LoadInt("ZhuiTongSaoMiaoKuangEndY", ZhuiTongSaoMiaoKuangEndY)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load ZhuiTongSaoMiaoKuangEndY!");
        return false;
    }

    if(!config.LoadDouble("coneAvoidanceKeepTime", coneAvoidanceKeepTime)){
        coneAvoidanceKeepTime = 5; // Default value
    }

    if(!config.LoadDouble("navigateMaxTurnStep", navigateMaxTurnStep)){
        navigateMaxTurnStep = 0.25;
    }

    if(!config.LoadInt("BufferResolutionX", BufferResolutionX)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load BufferResolutionX!");
        return false;
    }

    if(!config.LoadInt("BufferResolutionX", BufferResolutionY)){
        LOG_ERROR("ScreenCarPlanner::Set","cannot load BufferResolutionX!");
        return false;
    }

    // 是否对断续虚线做插值补全，默认关闭
    config.LoadBool("enableGapInterpolation", enableGapInterpolation);

    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::xOffsetToAngel",&xOffsetToAngel);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::singleLineOffset",&singleLineOffset);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::navigateMaxTurnStep", &navigateMaxTurnStep);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::enableGapInterpolation", reinterpret_cast<int*>(&enableGapInterpolation));
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::maxSearch",&maxSearch);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::hengTor",&hengTor);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::maxLayerSearch",&maxLayerSearch);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::gujiLength",&gujiLength);
    // DEBUG_BIND_PROPERTY_VARIABLE_DOUBLE("ScreenCarPlanner::chunZhuiZongAngleQiangDu",&chunZhuiZongAngleQiangDu);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::commonSpeed",&commonSpeed);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::speedBetweenLines",&speedBetweenLines);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::speedLeftLine",&speedLeftLine);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::speedRightLine",&speedRightLine);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::extraLines",&extraLines);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::intervalRay",&intervalRay);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::rayStep",&rayStep);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::ZhuiTongSaoMiaoKuangStartX",&ZhuiTongSaoMiaoKuangStartX);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::ZhuiTongSaoMiaoKuangStartY",&ZhuiTongSaoMiaoKuangStartY);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::ZhuiTongSaoMiaoKuangEndX",&ZhuiTongSaoMiaoKuangEndX);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::ZhuiTongSaoMiaoKuangEndY",&ZhuiTongSaoMiaoKuangEndY);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::BufferResolutionX",&BufferResolutionX);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::BufferResolutionY",&BufferResolutionY);
    // DEBUG_BIND_PROPERTY_VARIABLE_INT("ScreenCarPlanner::currentChannel",&currentChannel);

    // DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::xunXianPid.speed",&xunXianPid.speed);
    // DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::xunXianPid.turnRadium",&xunXianPid.turnRadium);
    // config.LoadInt("currentChannel", currentChannel);
    // DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::coneAvoidanceKeepTime",&coneAvoidanceKeepTime);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::LayerStep",&LayerStep);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::buttomSupportWidthDefault",&buttomSupportWidthDefault);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::buttomSupportWidthSearchAreaDefault",&buttomSupportWidthSearchAreaDefault);
    DEBUG_BIND_VARIABLE_DOUBLE("ScreenCarPlanner::timeFactor",&timeFactor);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::PaoDaoWidth",&PaoDaoWidth);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::upperSupportWidth",&upperSupportWidth);
    DEBUG_BIND_VARIABLE_INT("ScreenCarPlanner::lineWidth",&lineWidth);

    lineManager = new LineManager();
    return 0;
}

ScreenCarPlanner::~ScreenCarPlanner(){
    delete lineManager;
}

bool ScreenCarPlanner::IsLeftLineFound() const {
    return lineManager && !lineManager->newLineL.layers.empty();
}

bool ScreenCarPlanner::IsRightLineFound() const {
    return lineManager && !lineManager->newLineR.layers.empty();
}

template <typename T>
void InorderArrayIndexDelete(std::vector<T> array, int index){
    if(index < array.size()){
        array[index] = array[array.size() - 1];
        array.pop_back();
    }
    else {
        LOG_ERROR("InorderArrayIndexDelete", "index is out of size");
    }
}





// bool inline IsWhite(int x, int y){
    
//     // uchar pixel = thisCar_->data.image.at<uchar>(0, 0);
//     // return true;
//     return thisCar_->data.image.at<uchar>(0, 0);
// }

// bool inline IsBlue(int x, int y){

// }



CmdVel ScreenCarPlanner::Navigate(unsigned int mode){
    if(lastMode != mode){
        LOG_INFO("ScreenCarPlanner::Navigate", ("切换巡线模式: " + std::to_string(lastMode) + " -> " + std::to_string(mode)).c_str());
        lastMode = mode;
    }

    // 对打角做跳变限制，使用规划器配置的 navigateMaxTurnStep，避免模式切换时角度突变
    auto clampTurn = [this](CmdVel in){
        static bool inited = false;
        static double lastTurn = 0.0;
        double step = navigateMaxTurnStep; // 允许的最大变化量
        if(!inited){
            lastTurn = in.turnRadium;
            inited = true;
        } else {
            double delta = in.turnRadium - lastTurn;
            if(delta > step)      in.turnRadium = lastTurn + step;
            else if(delta < -step) in.turnRadium = lastTurn - step;
            lastTurn = in.turnRadium;
        }
        return in;
    };

    // --- 新增：绘制锥桶扫描框 ---
    // 动态计算绘图坐标，与 CheckBlueCone 逻辑保持一致
    // int drawCenter = thisCar_->buffer->cols / 2;
    // int drawTargetX = drawCenter + (int)xunXianTurn;
    // int drawWidth = ZhuiTongSaoMiaoKuangEndX - ZhuiTongSaoMiaoKuangStartX;
    // int drawStartX = drawTargetX - drawWidth / 2;
    // int drawEndX = drawTargetX + drawWidth / 2;

    // // Top
    // DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangStartY, 
    //                 drawEndX, ZhuiTongSaoMiaoKuangStartY, 
    //                 2, DebugColor(0, 255, 255));
    // // Bottom
    // DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangEndY, 
    //                 drawEndX, ZhuiTongSaoMiaoKuangEndY, 
    //                 2, DebugColor(0, 255, 255));
    // // Left
    // DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangStartY, 
    //                 drawStartX, ZhuiTongSaoMiaoKuangEndY, 
    //                 2, DebugColor(0, 255, 255));
    // // Right
    // DEBUG_DRAW_LINE(drawEndX, ZhuiTongSaoMiaoKuangStartY, 
    //                 drawEndX, ZhuiTongSaoMiaoKuangEndY, 
    //                 2, DebugColor(0, 255, 255));
    // -------------------------

    lineManager->Trive(*thisCar_->buffer);
    int center = thisCar_->buffer->cols / 2;
    
    if(mode == WALK_BETWEEN_LINES){
        Line zhongXian = lineManager->CalZhongXian();
        #ifdef DEBUG
                for(int i = zhongXian.strat; i < zhongXian.layers.size() ;i++){
                    int y = (thisCar_->buffer->rows - 1 - LayerStep / 2) - LayerStep * i;
                    if(y < 0) break; 
                    DEBUG_DRAW_POINT(zhongXian.layers[i],y,5,DebugColor(125,125,255));
                }
        #endif
        
                // 计算曲线
                if(!zhongXian.layers.empty()){
                    int ChaFenSum = 0;
                    for(int i = 0; i < zhongXian.layers.size();i++){
                        ChaFenSum += (zhongXian.layers[i] - center);
                    }
                    double ChaFenAverage = (double)ChaFenSum / (double)zhongXian.layers.size();
                    xunXianTurn = ChaFenAverage;
                    
                }
                DEBUG_DRAW_POINT(xunXianTurn + center,thisCar_->buffer->rows / 2,4,DebugColor(255,125,255));
            // 获取曲线计算pid
            if(!zhongXian.layers.empty()){
                xunXianPid = clampTurn({speedBetweenLines, xunXianTurn * xOffsetToAngel});
                // xunXianPid = {speedBetweenLines, xunXianTurn * xOffsetToAngel};
                // LOG_INFO("xunXianPid", "speed: %f, turnRadium: %f", xunXianPid.speed, xunXianPid.turnRadium);
            }
            return xunXianPid;
    }
    else if(mode == WALK_LEFT_LINE){
        const Line& leftLine = lineManager->newLineL;
        if(!leftLine.layers.empty()){
            int ChaFenSum = 0;
            for(int i = 0; i < leftLine.layers.size(); i++){
                int targetX = leftLine.layers[i] + singleLineOffset;
                ChaFenSum += (targetX - center);
                // 绘制虚拟中心线点组 (橙色)
                if (i < leftLine.ys.size()) {
                    DEBUG_DRAW_POINT(targetX, leftLine.ys[i], 3, DebugColor(255, 165, 0));
                }
            }
            double ChaFenAverage = (double)ChaFenSum / (double)leftLine.layers.size();
            xunXianTurn = ChaFenAverage;
            DEBUG_DRAW_POINT(xunXianTurn + center,thisCar_->buffer->rows / 2,4,DebugColor(255,125,255));
        }
        
        if(!lineManager->newLineL.layers.empty()){
            xunXianPid = clampTurn({speedLeftLine, xunXianTurn * xOffsetToAngel});
            // xunXianPid = {speedLeftLine, xunXianTurn * xOffsetToAngel};
            // LOG_INFO("xunXianPid", "speed: %f, turnRadium: %f", xunXianPid.speed, xunXianPid.turnRadium);
        }
        return xunXianPid;
    }
    else if(mode == WALK_RIGHT_LINE){
        const Line& rightLine = lineManager->newLineR;
        if(!rightLine.layers.empty()){
            int ChaFenSum = 0;
            for(int i = 0; i < rightLine.layers.size(); i++){
                int targetX = rightLine.layers[i] - singleLineOffset;
                ChaFenSum += (targetX - center);
                // 绘制虚拟中心线点组 (橙色)
                if (i < rightLine.ys.size()) {
                    DEBUG_DRAW_POINT(targetX, rightLine.ys[i], 3, DebugColor(255, 165, 0));
                }
            }
            double ChaFenAverage = (double)ChaFenSum / (double)rightLine.layers.size();
            xunXianTurn = ChaFenAverage;
            DEBUG_DRAW_POINT(xunXianTurn + center,thisCar_->buffer->rows / 2,4,DebugColor(255,125,255));
        }

        if(!lineManager->newLineR.layers.empty()){
            xunXianPid = clampTurn({speedRightLine, xunXianTurn * xOffsetToAngel});
            // xunXianPid = {speedRightLine, xunXianTurn * xOffsetToAngel};
            // LOG_INFO("xunXianPid", "speed: %f, turnRadium: %f", xunXianPid.speed, xunXianPid.turnRadium);
        }
        return xunXianPid;
    }
    else{
        return xunXianPid;
    }
}

int ScreenCarPlanner::CheckBlueCone() {
    if (!thisCar_->buffer || thisCar_->buffer->empty()) return 0;

    // 1. 获取配置坐标 (使用固定坐标，不随车身摆动)
    int startX = ZhuiTongSaoMiaoKuangStartX;
    int startY = ZhuiTongSaoMiaoKuangStartY;
    int endX = ZhuiTongSaoMiaoKuangEndX;
    int endY = ZhuiTongSaoMiaoKuangEndY;

    // 动态窗口
    int drawCenter = thisCar_->buffer->cols / 2;
    int drawTargetX = drawCenter + (int)xunXianTurn;
    int drawWidth = ZhuiTongSaoMiaoKuangEndX - ZhuiTongSaoMiaoKuangStartX;
    int drawStartX = drawTargetX - drawWidth / 2;
    int drawEndX = drawTargetX + drawWidth / 2;
    // Top
    DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangStartY, 
                    drawEndX, ZhuiTongSaoMiaoKuangStartY, 
                    2, DebugColor(0, 255, 255));
    // Bottom
    DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangEndY, 
                    drawEndX, ZhuiTongSaoMiaoKuangEndY, 
                    2, DebugColor(0, 255, 255));
    // Left
    DEBUG_DRAW_LINE(drawStartX, ZhuiTongSaoMiaoKuangStartY, 
                    drawStartX, ZhuiTongSaoMiaoKuangEndY, 
                    2, DebugColor(0, 255, 255));
    // Right
    DEBUG_DRAW_LINE(drawEndX, ZhuiTongSaoMiaoKuangStartY, 
                    drawEndX, ZhuiTongSaoMiaoKuangEndY, 
                    2, DebugColor(0, 255, 255));

    // 2. 坐标容错处理
    if (startX > endX) std::swap(startX, endX);
    if (startY > endY) std::swap(startY, endY);
    startX = std::max(0, startX);
    startY = std::max(0, startY);
    endX = std::min(thisCar_->buffer->cols, endX);
    endY = std::min(thisCar_->buffer->rows, endY);

    if (startX >= endX || startY >= endY) return 0;

    int count = 0;
    int leftCount = 0;
    int rightCount = 0;
    int screenCenterX = thisCar_->buffer->cols / 2;

    // // 调试：绘制扫描框 (黄色)
    // DEBUG_DRAW_LINE(startX, startY, endX, startY, 1, DebugColor(255, 255, 0));
    // DEBUG_DRAW_LINE(startX, endY, endX, endY, 1, DebugColor(255, 255, 0));
    // DEBUG_DRAW_LINE(startX, startY, startX, endY, 1, DebugColor(255, 255, 0));
    // DEBUG_DRAW_LINE(endX, startY, endX, endY, 1, DebugColor(255, 255, 0));
    // // 绘制屏幕中心分界线 (青色)
    DEBUG_DRAW_LINE(drawTargetX, ZhuiTongSaoMiaoKuangStartY, drawTargetX, ZhuiTongSaoMiaoKuangEndY, 5, DebugColor(0, 255, 255));

    int minGrayFound = 255;
    int maxGrayFound = 0;
    long sumGray = 0; // 用于计算平均灰度

    for (int y = ZhuiTongSaoMiaoKuangStartY; y < ZhuiTongSaoMiaoKuangEndY; ++y) {
        const uchar* row = thisCar_->buffer->ptr<uchar>(y);
        for (int x = drawStartX; x < drawEndX; ++x) {
            int val = row[x];
            
            // 3. 收紧阈值 (105 - 135) 
            // 目标值 116。收紧范围以过滤跑道线边缘(渐变色)和阴影
            if (val > 119 && val < 121) {
                count++;
                sumGray += val;
                // 绘制识别到的点 (红色)
                // DEBUG_DRAW_POINT(x, y, 1, DebugColor(255, 0, 0));

                if (x < screenCenterX) leftCount++;
                else rightCount++;
            }
        }
    }

    int detectedPos = 0;
    if (count >= 10) {
        int avgGray = sumGray / count;
        if (leftCount > rightCount) {
            detectedPos = 1; // Left
            // LOG_INFO("ScreenCarPlanner", "Cone: LEFT (L:%d R:%d AvgGray:%d)", leftCount, rightCount, avgGray);
        } else {
            detectedPos = 3; // Right
            // LOG_INFO("ScreenCarPlanner", "Cone: RIGHT (L:%d R:%d AvgGray:%d)", leftCount, rightCount, avgGray);
        }
    }

    if (detectedPos != 0) {
        consecutiveConeFrames++;
        consecutiveNoConeFrames = 0;
    } else {
        consecutiveConeFrames = 0;
        consecutiveNoConeFrames++;
    }

    if (!isAvoidingCone) {
        if (consecutiveConeFrames >= 10) {
            isAvoidingCone = true;
            lastConePos = detectedPos;
            avoidanceStartTime = std::chrono::steady_clock::now();

            const char* posText = "未知";
            if (lastConePos == 1) posText = "左侧";
            else if (lastConePos == 3) posText = "右侧";

            LOG_INFO("ScreenCarPlanner", "锥桶避障已激活 (位置: %s)", posText);
            return lastConePos;
        }
        return 0;
    } else {
        // In avoidance mode
        if (detectedPos != 0) {
            lastConePos = detectedPos; // Update position
        }

        auto now = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = now - avoidanceStartTime;

        if (consecutiveNoConeFrames >= 10 && elapsed.count() > coneAvoidanceKeepTime) {
            isAvoidingCone = false;
            LOG_INFO("ScreenCarPlanner", "锥桶避障已解除");
            return 0;
        }
        
        return lastConePos;
    }
}
