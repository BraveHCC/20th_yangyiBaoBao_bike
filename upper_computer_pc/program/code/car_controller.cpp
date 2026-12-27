#include "config.h"
#include <chrono>
#include "car_robot/derived/car_controller.h"

#include "car_robot/derived/screen_car_planner.h"
#include "car_robot/my_log.h"

#include "car_object.h"
#include "myalgorithm.h"

#include "debug_visualization.h"

#include <cmath>
#include <unordered_map>
#include <fstream>
#include <sstream>

static std::unordered_map<std::string,Stage> remap = {
    {"START_STOP", Stage::START_STOP},
    {"WALK", Stage::WALK},
    {"THROUGH_DECELERATION_STRIP", Stage::THROUGH_DECELERATION_STRIP},
    {"STOP_ON_ZEBRA_CROSSING", Stage::STOP_ON_ZEBRA_CROSSING},
    {"CHANGE_WAY", Stage::CHANGE_WAY},
    {"THROUGH_STOP_STRIP", Stage::THROUGH_STOP_STRIP}
};



static std::unordered_map<Stage,std::string> map = {
    {Stage::START_STOP,"START_STOP"},
    {Stage::WALK, "WALK"},
    {Stage::THROUGH_DECELERATION_STRIP, "THROUGH_DECELERATION_STRIP"},
    {Stage::STOP_ON_ZEBRA_CROSSING, "STOP_ON_ZEBRA_CROSSING"},
    {Stage::CHANGE_WAY, "CHANGE_WAY"},
    {Stage::THROUGH_STOP_STRIP, "THROUGH_STOP_STRIP"}
};
CarController::CarController(CarObject* thisCar):IController(thisCar){}

int CarController::Set(SimpleYAML& configYamlFile){
    if(!thisCar_){
        LOG_ERROR("Controller::Init", "无法获取主车");
        return 1;
    } 
    planner = thisCar_->planner.get();
    if(!planner) {
        LOG_ERROR("Controller::Init", "无法获取planner");
        return 2;
    }

    if(!configYamlFile.LoadInt("ZhuiTongDistance",ZhuiTongDistance)){
        LOG_ERROR("Controller::Init", "无法获取ZhuiTongDistance");
        return 3;
    }
    if(!configYamlFile.LoadDouble("ZhuiTongBiLi",ZhuiTongBiLi)){
        LOG_ERROR("Controller::Init", "无法获取ZhuiTongBiLi");
        return 4;
    }
    if(!configYamlFile.LoadInt("ZhuiTongWidth",ZhuiTongWidth)){
        LOG_ERROR("Controller::Init", "无法获取ZhuiTongWidth");
        return 5;
    }

    // 读取转向标志 ROI（可选）
    configYamlFile.LoadInt("TurnSignROIStart_col", TurnSignROIStart_col);
    configYamlFile.LoadInt("TurnSignROIStart_row", TurnSignROIStart_row);
    configYamlFile.LoadInt("TurnSignROIEnd_col",   TurnSignROIEnd_col);
    configYamlFile.LoadInt("TurnSignROIEnd_row",   TurnSignROIEnd_row);

    DEBUG_BIND_VARIABLE_INT("CarController::ZhuiTongDistance",&ZhuiTongDistance);
    DEBUG_BIND_VARIABLE_DOUBLE("CarController::ZhuiTongDistance",&ZhuiTongBiLi);
    DEBUG_BIND_VARIABLE_INT("CarController::ZhuiTongWidth",&ZhuiTongWidth);

#ifdef DEBUG
    std::string startState;
    configYamlFile.LoadString("startState",startState);
    if(remap.count(startState)){
        ChangeState(remap[startState]);
    }
#else
    ChangeState(Stage::START_STOP);
#endif


    return 0;
}


int CarController::CheckZhuiTong(const cv::Mat& map){
    int y = map.rows - 1 - ZhuiTongDistance;
    int center = map.cols / 2;
    int zuobian = std::max(center- ZhuiTongWidth,0);
    int youbian = std::min(center+ ZhuiTongWidth,map.cols-1);
    int Xturn = 0;
    int currentCount = 0;
    DEBUG_DRAW_LINE(zuobian,y,youbian,y,2,DebugColor(125,255,125));
    for(int i = zuobian; i < youbian;i++){
        if(IsBlue(map,i,y)){
            Xturn += (i - center) >= 0 ? 1 : -1;
            DEBUG_DRAW_POINT(i,y,2,DebugColor(255,125,125));
            currentCount++;
        }
        
    }
    LOG_INFO("CarController::CheckZhuiTong",":%d %d ",Xturn,(int)((double)ZhuiTongWidth * ZhuiTongBiLi));
    if(currentCount > (int)((double)ZhuiTongWidth * ZhuiTongBiLi)){
        return Xturn >= 0 ? 1 : -1;
    }
    return 0;

}

struct TurnChip
{
    CmdVel cmd;
    double time = 0.0;
};


void CarController::AsynBiZhang(int turnMode){
    static std::vector<TurnChip> sequence = std::move([]()->std::vector<TurnChip> {
        std::vector<TurnChip> result;
        std::ifstream fin("turn_sequence.txt");
        if (!fin.is_open()) {
            std::cerr << "Failed to open file\n";
            return result;
        }

        std::string line;
        std::getline(fin, line); // 跳过第一行
        while (std::getline(fin, line)) {
            std::istringstream iss(line);

            double a, b, c;
            if (iss >> a >> b >> c) {
                result.push_back({{a, b}, {c}}); 
            } else {
                // 当前行数据不合法（不足3个数或格式错误）
                LOG_ERROR("CarController::AsynBiZhang","Invalid line");
            }
        }

        fin.close();
        return result;
    }());

    if (!turnMode || sequence.empty()) return;
    LOG_INFO("CarController::AsynBiZhang","发生转弯: %s", turnMode==1 ? "左" : "右");
    
    int count = 0;
    double nextTime = GetTimeMs() + sequence[0].time;

    while (count < sequence.size()) {
        double now = GetTimeMs();
        if (now >= nextTime) {
            ++count;
            if (count >= sequence.size()) break;
            nextTime += sequence[count].time;
        }

        auto cmd = sequence[count].cmd;
        cmd.turnRadium *= turnMode;
        thisCar_->SendCmdVel(cmd);

        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    isTurning = false;
    LOG_INFO("CarController::AsynBiZhang","转弯结束");
    return;
}

void CarController::MakeChoice(){

    // 获取当前时间，单位为秒。使用 steady_clock（程序运行时的单调时钟）
    double newTime = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now().time_since_epoch()).count();
    double deltaTime = newTime - lastTime;
    switch (stage)
    {
    case Stage::START_STOP:
        if(isChange){
            isChange = false;
            startStopCountTime = 0.0;
        }
        startStopCountTime += deltaTime;
        if(startStopCountTime > 32.0){
            ChangeState(Stage::WALK);
            break;
        }
        thisCar_->SendCmdVel();
        break;
    case Stage::WALK:
        if(CheckingIsStrip()){
            ChangeState(Stage::THROUGH_DECELERATION_STRIP);
            break;
        }
        if(CheckZebraCRossing()){
            ChangeState(Stage::STOP_ON_ZEBRA_CROSSING);
            break;
        }
        if(!isTurning){
             if(turnThread) {
                turnThread->join();
                turnThread = nullptr;
            }
            // int result = CheckZhuiTong(*thisCar_->buffer);
            // int result = false;
            // if(result != 0){
            //     isTurning = true;
            //     turnThread = std::make_unique<std::thread>(&CarController::AsynBiZhang,this,result);
            // }
            // else{
                // 自动切换巡线模式
                ScreenCarPlanner* sp = dynamic_cast<ScreenCarPlanner*>(planner);
                if(sp) {
                    // 检查蓝色锥桶
                    int conePos = sp->CheckBlueCone();
                    if (conePos == 1) { // 左边有锥桶 -> 切右单线
                        // LOG_INFO("CarController", "检测到左侧锥桶，切换至右单线巡线");
                        thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_RIGHT_LINE)));
                    } else if (conePos == 3) { // 右边有锥桶 -> 切左单线
                        // LOG_INFO("CarController", "检测到右侧锥桶，切换至左单线巡线");
                        thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_LEFT_LINE)));
                    } else if (conePos == 2) { // 中间有锥桶 -> 默认切右单线
                        // LOG_INFO("CarController", "检测到中间锥桶，切换至右单线巡线");
                        thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_RIGHT_LINE)));
                    } else {
                        // 无锥桶，执行常规自动切换逻辑
                        // LOG_INFO("CarController", "无锥桶，执行常规逻辑");
                       
                        auto cmd = planner->Navigate(static_cast<unsigned int>(WALK_BETWEEN_LINES));
                        // LOG_INFO("SendCmdVel", "speed: %f, turnRadium: %f", cmd.speed, cmd.turnRadium);
                        thisCar_->SendCmdVel(cmd);
                    }
                } else {
                    thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_BETWEEN_LINES)));
                }
            // }
        }
       
           
        
        break;
    case Stage::THROUGH_DECELERATION_STRIP:
        if(CheckingIsOverStrip()){
            ChangeState(Stage::WALK);
            break;
        }
        thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(Stage::THROUGH_DECELERATION_STRIP)));
        break;
    case Stage::STOP_ON_ZEBRA_CROSSING:
        if(isChange){
            isChange = false;
            StopOnCrossingCountTime = 0.0;
            // 进入斑马线停车阶段，重置一次转向投票器
            if(thisCar_ && thisCar_->camera){
                thisCar_->camera->detectTurnSignByVote(TurnSignROIStart_col, TurnSignROIEnd_col,
                                                       TurnSignROIStart_row, TurnSignROIEnd_row,
                                                       true);
            }
        }
        StopOnCrossingCountTime += deltaTime;
        if(StopOnCrossingCountTime > checkCountTime){
            Getturn();
            if(oldturn != turn && oldturn != 0){
                LOG_ERROR("Controller","查出不一致转向: %d, %d",oldturn,turn);
            }
        }
        if(StopOnCrossingCountTime > 10.0){
            ChangeState(Stage::CHANGE_WAY);
            break;
        }
        thisCar_->SendCmdVel();
        break;
    case Stage::CHANGE_WAY:
        if(CheckCloseStopLine()){
            ChangeState(Stage::THROUGH_STOP_STRIP);
            break;
        }
        // 根据在斑马线阶段锁存的转向结果，执行对应单线巡线
        if(turn == -1){
            thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_LEFT_LINE)));
        }
        else if(turn == 1){
            thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_RIGHT_LINE)));
        }
        else{
            thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(WALK_BETWEEN_LINES)));
        }
        break;
    case Stage::THROUGH_STOP_STRIP:
        if(CheckingIsOverStrip()){
            LOG_INFO("Controller","THROUGH_STOP_STRIP 完成");
            thisCar_->SendCmdVel();
            thisCar_->SendCmdVel();
            thisCar_->SendCmdVel();
            thisCar_->Abort();
            break;
        }
        thisCar_->SendCmdVel(planner->Navigate(static_cast<unsigned int>(Stage::THROUGH_STOP_STRIP)));
        break;
    default:
        break;
    }

    lastTime = newTime;
}

void CarController::ChangeState(Stage v){
    if(stage != v){
        LOG_INFO("Controller::ChangeState", "切换状态: %s -> %s", map[stage].c_str(), map[v].c_str());
    }
    isChange = true;
    stage = v;
}

bool CarController::CheckingIsStrip(){
    return false;
}
bool CarController::CheckingIsOverStrip(){
    return false;
}
bool CarController::CheckZebraCRossing(){
    if(thisCar_ && thisCar_->camera){
        // 参数说明：
        // col_start, col_end: 扫描的列范围（例如图像中间部分）
        // row_start, row_end: 扫描的行范围（例如图像中下部）
        // row_step: 行扫描步长
        // rises_thresh: 上升沿数量阈值（斑马线通常有很多条纹）
        // min_hit_rows: 至少有多少行满足条件才算这一帧检测到
        // consecutive_frames: 连续多少帧检测到才算确认
        // reset: 是否重置状态
        
        // 假设图像宽度 640，高度 480
        // 扫描中间区域 [100, 540]，高度 [200, 400]
        return thisCar_->camera->detectZebraByRises(
            100, 540,   // col range
            200, 400,   // row range
            5,          // row step
            5,          // rises threshold (至少5个上升沿，即5条白线)
            10,         // min hit rows
            3,          // consecutive frames
            false       // reset
        );
    }
    return false;   
}
bool CarController::CheckCloseStopLine(){
    return false;
}
bool CarController::CheckOverStopLine(){
    return false;
}

void CarController::Getturn(){
    // 使用相机的蓝色转向标志检测（投票锁存）
    if(thisCar_ && thisCar_->camera){
        TurnDir dir = thisCar_->camera->detectTurnSignByVote(
            TurnSignROIStart_col, TurnSignROIEnd_col,
            TurnSignROIStart_row, TurnSignROIEnd_row,
            false
        );
        oldturn = turn;
        if(dir == TurnDir::Left) turn = -1;
        else if(dir == TurnDir::Right) turn = 1;
        else turn = 0;
        const char* dir_text = (dir == TurnDir::Left) ? "左" : (dir == TurnDir::Right ? "右" : "未知");
        LOG_INFO("CarController::TurnSign","当前投票结果: %s", dir_text);
    }
}