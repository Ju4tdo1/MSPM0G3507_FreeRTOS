/**
 * @file    Line_cal.h
 * @brief   8 路灰度循迹位置解算与路口支路选择模块
 *
 * 本模块只保留三种循迹模式：
 *
 * 1. 普通循迹：沿当前最接近传感器中心的黑线行驶；
 * 2. 偏左循迹：普通路段仍沿中线行驶，进入路口后选择最左侧支路线；
 * 3. 偏右循迹：普通路段仍沿中线行驶，进入路口后选择最右侧支路线。
 *
 * 注意：
 * “偏左循迹/偏右循迹”不再表示人为设置目标位置偏左或偏右，
 * 而是表示在路口出现多条可选黑线时，分别跟随最左侧或最右侧黑线。
 */

#ifndef __LINE_CAL_H
#define __LINE_CAL_H

#include <stdbool.h>
#include <stdint.h>
#include "motor.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 *  可调参数
 * ========================================================================= */

/**
 * @brief 判定为宽黑线/路口的最少黑线探头数量。
 *
 * 8 路探头中，检测到黑线的探头数量达到该值时，
 * Line_cal_is_junction() 返回 true。
 *
 * 推荐值：
 * - 4：路口检测较灵敏，但较宽的普通线也可能被识别为路口；
 * - 5：默认值，兼顾灵敏度和抗误判；
 * - 6：更保守，适合路口横线较宽的赛道。
 */
#ifndef LINE_CAL_JUNCTION_LED_THRESHOLD
#define LINE_CAL_JUNCTION_LED_THRESHOLD    (5U)
#endif

/**
 * @brief 宽黑线只有一个连续区域时，左右支路模式用于取边缘的探头数。
 *
 * 例如 8 个探头全部压在黑线上：
 * - 偏左循迹取最左侧 2 个探头的位置；
 * - 偏右循迹取最右侧 2 个探头的位置。
 *
 * 这样即使路口表现为一整块连续宽黑线，也能产生明确的左右转向误差。
 */
#ifndef LINE_CAL_WIDE_LINE_EDGE_WIDTH
#define LINE_CAL_WIDE_LINE_EDGE_WIDTH      (2U)
#endif

/**
 * @brief 有效误差的滑动平均长度。
 *
 * 数值越大，输出越平稳，但进入路口后的响应会更慢。
 * 对小车循迹建议使用 2~3。
 */
#ifndef LINE_CAL_ERROR_FILTER_SIZE
#define LINE_CAL_ERROR_FILTER_SIZE         (3U)
#endif

/* =========================================================================
 *  类型定义
 * ========================================================================= */

/**
 * @brief 循迹模式。
 */
typedef enum {
    /** 普通循迹：选择最接近 8 路探头中心的连续黑线。 */
    LINE_CAL_TRACK_CENTER = 0,

    /**
     * 偏左循迹：
     * - 普通单线路段仍然跟随该线中心，不会主动贴左；
     * - 出现多条线时选择最左侧连续黑线；
     * - 出现一整块宽黑线时取宽黑线左边缘，引导车辆进入左支路。
     */
    LINE_CAL_TRACK_LEFT = 1,

    /**
     * 偏右循迹：
     * - 普通单线路段仍然跟随该线中心，不会主动贴右；
     * - 出现多条线时选择最右侧连续黑线；
     * - 出现一整块宽黑线时取宽黑线右边缘，引导车辆进入右支路。
     */
    LINE_CAL_TRACK_RIGHT = 2
} LineCalTrackMode;

/*
 * 兼容旧工程中已有的模式名称。
 * 新代码建议使用 LINE_CAL_TRACK_CENTER / LEFT / RIGHT。
 */
#define LINE_CAL_TRACK_ALL          LINE_CAL_TRACK_CENTER
#define LINE_CAL_TRACK_LEFT_EDGE    LINE_CAL_TRACK_LEFT
#define LINE_CAL_TRACK_RIGHT_EDGE   LINE_CAL_TRACK_RIGHT

/* =========================================================================
 *  公共接口
 * ========================================================================= */

/**
 * @brief 初始化循迹解算模块。
 *
 * 初始化后默认处于 LINE_CAL_TRACK_CENTER 普通循迹模式。
 * 使用 Line_cal_get_error() 前必须调用一次。
 */
void Line_cal_init(void);

/**
 * @brief 设置循迹模式。
 *
 * @param mode 目标模式：
 *             - LINE_CAL_TRACK_CENTER：普通循迹；
 *             - LINE_CAL_TRACK_LEFT：路口选择左支路；
 *             - LINE_CAL_TRACK_RIGHT：路口选择右支路。
 *
 * @note 模式改变时，内部误差滤波历史会自动清空，防止旧模式数据
 *       影响新的支路选择。不要在每一次控制循环中反复设置相同模式，
 *       应仅在路线状态发生改变时调用。
 */
void Line_cal_set_mode(LineCalTrackMode mode);

/**
 * @brief 获取当前循迹模式。
 */
LineCalTrackMode Line_cal_get_mode(void);

/**
 * @brief 读取灰度二值位图，并计算当前循迹误差。
 *
 * @return 归一化循迹误差，通常位于 -1.0 ~ +1.0：
 *         - 负值：选中的黑线位于传感器左侧，小车应向左修正；
 *         - 0：选中的黑线位于传感器中心；
 *         - 正值：选中的黑线位于传感器右侧，小车应向右修正。
 *
 * 可直接用于现有代码：
 * @code
 * line_pid_obj.target  = 0.0f;
 * line_pid_obj.measure = Line_cal_get_error();
 * @endcode
 *
 * 内部流程：
 * 1. 从灰度驱动读取 Digtal；
 * 2. 转换为 bit=1 表示黑线的位图；
 * 3. 统计黑线探头数和连续黑线段数；
 * 4. 根据模式选择中心线、最左线或最右线；
 * 5. 宽黑线不会被过滤，而是作为路口信息保留；
 * 6. 对误差做小窗口平均后输出。
 */
float Line_cal_get_error(void);

/**
 * @brief 当前是否检测到路口特征。
 *
 * 满足下面任一条件即返回 true：
 * - 黑线探头数量达到 LINE_CAL_JUNCTION_LED_THRESHOLD；
 * - 同时检测到两段或更多互不连续的黑线。
 *
 * 该标志表示当前传感器画面具有“路口/分支”特征，
 * 不会自动修改循迹模式，具体选择左支路还是右支路仍由
 * Line_cal_set_mode() 决定。
 */
bool Line_cal_is_junction(void);

/**
 * @brief 当前是否检测到至少一条黑线。
 */
bool Line_cal_has_line(void);

/**
 * @brief 获取当前黑线位图。
 *
 * @return 8 位位图，bit=1 表示对应探头检测到黑线。
 *
 * @warning 本模块约定 bit0 为物理最左侧探头，bit7 为物理最右侧探头。
 *          如果实测方向相反，应调整灰度驱动中的 Direction 配置。
 */
uint8_t Line_cal_get_bitmap(void);

/**
 * @brief 获取当前检测到黑线的探头数量，范围 0~8。
 */
uint8_t Line_cal_get_led_count(void);

/**
 * @brief 获取当前连续黑线段数量。
 *
 * 例如：
 * - 0b00011000：1 段；
 * - 0b01100110：2 段；
 * - 0b11111111：1 段宽黑线。
 */
uint8_t Line_cal_get_line_count(void);

/**
 * @brief 获取本次解算所选择的黑线位置。
 *
 * @return 位置范围为 0.0~7.0，3.5 为传感器中心；
 *         当前完全丢线时返回 -1.0f。
 *
 * 该接口主要用于串口调试和观察支路选择是否正确。
 */
float Line_cal_get_selected_position(void);

//根据循迹速度选择pid参数
void Line_select_pid_param(void);


#ifdef __cplusplus
}
#endif

#endif /* __LINE_CAL_H */
