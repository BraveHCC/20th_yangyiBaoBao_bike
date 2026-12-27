#pragma once

#include <opencv2/opencv.hpp>

//转向标志识别的枚举类型
enum class TurnDir { Unknown = 0, Left = 1, Right = 2 };

/**
 * @brief 相机功能的抽象基类
 * 为实时相机采集和视频文件读取提供统一的接口
 */
class ICamera {
public:
    virtual ~ICamera() = default;

    /**
     * @brief 打开相机/视频源
     * @return 成功打开返回true，否则返回false
     */
    virtual bool open() = 0;

    /**
     * @brief 从数据源捕获/获取下一帧图像
     * @return 成功捕获帧返回true，否则返回false
     */
    virtual bool grab() = 0;

    /// 获取最近一次 grab() 得到的图像
    /// channel = 0: 原始彩色
    /// channel = 1: 预处理结果
    virtual const cv::Mat& getFrame(int Channel = 0) const = 0;

    /**
     * @brief 关闭相机/视频源
     */
    virtual void close() = 0;

    /**
     * @brief 检查相机/视频源当前是否处于打开状态
     * @return 已打开返回true，否则返回false
     */
    virtual bool isOpened() const = 0;

    // ================= 斑马线检测接口 =================
    // 斑马线检测：抽样 + 连续帧确认 + 锁存（确认后不再扫描）
    virtual int detectZebraByRises(int col_start, int col_end,
                        int row_start, int row_end,
                        int row_step,
                        int rises_thresh,
                        int min_hit_rows,
                        int consecutive_frames,
                        bool reset=false){return 0;}
    // ================= 转向标志检测接口 =================                       
    // 转向标志检测：在指定 ROI 内投票；reset=true 清空锁存/窗口
virtual TurnDir detectTurnSignByVote(int col_start, int col_end,
                                     int row_start, int row_end,
                                     bool reset=false)
{ return TurnDir::Unknown; }



};