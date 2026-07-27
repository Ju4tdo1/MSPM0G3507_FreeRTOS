/**
 * @file    Line_cal.c
 * @brief   8 路灰度循迹位置解算与路口支路选择模块
 *
 * 设计目标：
 *
 * 1. 普通路段稳定跟随单条黑线中心；
 * 2. 设置为偏左循迹后，在路口选择最左侧支路线；
 * 3. 设置为偏右循迹后，在路口选择最右侧支路线；
 * 4. 宽黑线不再作为异常数据丢弃，而是保留并作为路口标志；
 * 5. 删除“目标位置偏左/偏右”的功能，左右模式只负责选择支路。
 *
 * 与灰度驱动的位定义：
 *
 * - No_Mcu_Ganv_Grayscale_Sensor 中 Digtal bit=1 表示白色；
 * - 本模块内部 bitmap bit=1 表示黑线；
 * - 因此内部位图由 ~Digtal 得到；
 * - bit0 必须对应物理最左侧探头，bit7 对应物理最右侧探头。
 */

#include "Line_cal.h"
#include "../Board_Device/No_Mcu_Ganv_Grayscale_Sensor_Config.h"

#include <math.h>
#include <string.h>

/* =========================================================================
 *  内部常量
 * ========================================================================= */

#define LINE_CAL_SENSOR_COUNT       (8U)
#define LINE_CAL_SENSOR_CENTER      (3.5f)
#define LINE_CAL_ERROR_SCALE        (3.5f)
#define LINE_CAL_MAX_SEGMENT_COUNT  (4U)

/* =========================================================================
 *  内部类型
 * ========================================================================= */

/**
 * @brief 一段连续黑线的信息。
 *
 * 例如位图 0b01100110 中存在两段黑线：
 * - 第一段 start=1, end=2, center=1.5；
 * - 第二段 start=5, end=6, center=5.5。
 */
typedef struct {
    uint8_t start;
    uint8_t end;
    uint8_t width;
    float   center;
} LineCalSegment;

/**
 * @brief 模块内部运行状态。
 */
typedef struct {
    /* 当前传感器结果 */
    uint8_t bitmap;                /**< bit=1 表示检测到黑线 */
    uint8_t led_count;             /**< 检测到黑线的探头数量 */
    uint8_t line_count;            /**< 连续黑线段数量 */
    bool    has_line;              /**< 当前是否至少检测到一条线 */
    bool    junction;              /**< 当前是否具有路口特征 */

    /* 循迹配置与解算结果 */
    LineCalTrackMode mode;         /**< 当前普通/偏左/偏右循迹模式 */
    float selected_position;       /**< 本次选择的黑线位置，0~7 */
    float raw_error;               /**< 未滤波误差 */
    float filtered_error;          /**< 滤波后输出误差 */
    float last_valid_error;        /**< 丢线时暂时保持的最近有效误差 */

    /* 小窗口误差平均 */
    float   error_history[LINE_CAL_ERROR_FILTER_SIZE];
    uint8_t error_history_count;
    uint8_t error_history_index;
} LineCalState;

static LineCalState line_cal;

/* =========================================================================
 *  内部工具函数：滤波状态管理
 * ========================================================================= */

/**
 * @brief 清空误差平均历史。
 *
 * 切换普通/偏左/偏右模式时调用，避免切换前的误差拖慢新的转向响应。
 */
static void Line_cal_reset_error_filter(void)
{
    memset(line_cal.error_history, 0, sizeof(line_cal.error_history));
    line_cal.error_history_count = 0U;
    line_cal.error_history_index = 0U;
    line_cal.raw_error           = 0.0f;
    line_cal.filtered_error      = 0.0f;
    line_cal.last_valid_error    = 0.0f;
    line_cal.selected_position   = -1.0f;
}

/**
 * @brief 将一个有效误差写入循环缓冲区并求平均。
 */
static float Line_cal_filter_error(float error)
{
    line_cal.error_history[line_cal.error_history_index] = error;
    line_cal.error_history_index++;

    if (line_cal.error_history_index >= LINE_CAL_ERROR_FILTER_SIZE) {
        line_cal.error_history_index = 0U;
    }

    if (line_cal.error_history_count < LINE_CAL_ERROR_FILTER_SIZE) {
        line_cal.error_history_count++;
    }

    float sum = 0.0f;
    for (uint8_t i = 0U; i < line_cal.error_history_count; i++) {
        switch (i)
        {
        case 0:
                sum += line_cal.error_history[i]*0.5;
            break;
        case 1:
                sum += line_cal.error_history[i]*0.3;
            break;
        case 2:
                sum += line_cal.error_history[i]*0.2;
            break;
        default:
            break;
        }

    }

    return line_cal.error_history[0] ;
}

/* =========================================================================
 *  内部工具函数：读取位图并统计路口特征
 * ========================================================================= */

/**
 * @brief 从灰度驱动读取二值结果并转换为黑线位图。
 *
 * 灰度驱动：Digtal bit=1 表示白色，bit=0 表示黑色；
 * 本模块：bitmap bit=1 表示黑线。
 */
static void Line_cal_update_bitmap(void)
{
    const uint8_t raw = Get_Digtal_For_User(&sensor);

    line_cal.bitmap     = (uint8_t)(~raw);
    line_cal.led_count  = 0U;
    line_cal.line_count = 0U;

    for (uint8_t i = 0U; i < LINE_CAL_SENSOR_COUNT; i++) {
        if ((line_cal.bitmap & (uint8_t)(1U << i)) != 0U) {
            line_cal.led_count++;

            /*
             * 当前探头是黑线，并且它是本连续段的最后一个黑线探头时，
             * 连续黑线段数量加一。
             */
            if ((i == (LINE_CAL_SENSOR_COUNT - 1U)) ||
                ((line_cal.bitmap & (uint8_t)(1U << (i + 1U))) == 0U)) {
                line_cal.line_count++;
            }
        }
    }

    line_cal.has_line = (line_cal.led_count > 0U);

    /*
     * 路口判定：
     *
     * 1. 多灯：横向宽黑线、十字路口或 T 字路口通常会同时压亮很多探头；
     * 2. 多段：分叉路口可能表现为两段互不连续的黑线。
     *
     * 宽黑线在这里仅被标记为路口，绝不会被当作错误数据丢弃。
     */
    line_cal.junction =
        (line_cal.led_count >= LINE_CAL_JUNCTION_LED_THRESHOLD) ||
        (line_cal.line_count >= 2U);
}

/* =========================================================================
 *  内部工具函数：连续黑线段提取
 * ========================================================================= */

/**
 * @brief 从位图中提取所有连续黑线段。
 *
 * @param bitmap       bit=1 表示黑线的 8 位位图。
 * @param segments     输出连续线段数组。
 * @param max_segments 数组最大容量。
 * @return 实际提取到的连续线段数量。
 */
static uint8_t Line_cal_extract_segments(uint8_t bitmap,
                                         LineCalSegment *segments,
                                         uint8_t max_segments)
{
    uint8_t count = 0U;
    uint8_t i     = 0U;

    while ((i < LINE_CAL_SENSOR_COUNT) && (count < max_segments)) {
        /* 跳过白色探头，寻找下一段黑线的起点。 */
        while ((i < LINE_CAL_SENSOR_COUNT) &&
               ((bitmap & (uint8_t)(1U << i)) == 0U)) {
            i++;
        }

        if (i >= LINE_CAL_SENSOR_COUNT) {
            break;
        }

        const uint8_t start = i;

        /* 找到当前连续黑线段的终点。 */
        while (((i + 1U) < LINE_CAL_SENSOR_COUNT) &&
               ((bitmap & (uint8_t)(1U << (i + 1U))) != 0U)) {
            i++;
        }

        const uint8_t end   = i;
        const uint8_t width = (uint8_t)(end - start + 1U);

        segments[count].start  = start;
        segments[count].end    = end;
        segments[count].width  = width;
        segments[count].center = ((float)start + (float)end) * 0.5f;
        count++;
        i++;
    }

    return count;
}

/**
 * @brief 在普通循迹模式下选择最接近传感器中心的连续黑线。
 */
static float Line_cal_select_center_segment(const LineCalSegment *segments,
                                            uint8_t segment_count)
{
    uint8_t best_index = 0U;
    float best_distance = fabsf(segments[0U].center - LINE_CAL_SENSOR_CENTER);

    for (uint8_t i = 1U; i < segment_count; i++) {
        const float distance =
            fabsf(segments[i].center - LINE_CAL_SENSOR_CENTER);

        if (distance < best_distance) {
            best_distance = distance;
            best_index    = i;
        }
    }

    return segments[best_index].center;
}

/**
 * @brief 从一个连续宽黑线区域中取左边缘位置。
 *
 * 当 T 字路口或十字路口使 8 路探头看到一整块连续宽黑线时，
 * 线段中心通常仍是 3.5，无法产生左转误差。
 *
 * 因此偏左循迹模式取该宽线最左侧若干个探头的平均位置。
 */
static float Line_cal_select_wide_left_edge(const LineCalSegment *segment)
{
    uint8_t sample_width = segment->width;

    if (sample_width > LINE_CAL_WIDE_LINE_EDGE_WIDTH) {
        sample_width = LINE_CAL_WIDE_LINE_EDGE_WIDTH;
    }

    const uint8_t last =
        (uint8_t)(segment->start + sample_width - 1U);

    return ((float)segment->start + (float)last) * 0.5f;
}

/**
 * @brief 从一个连续宽黑线区域中取右边缘位置。
 */
static float Line_cal_select_wide_right_edge(const LineCalSegment *segment)
{
    uint8_t sample_width = segment->width;

    if (sample_width > LINE_CAL_WIDE_LINE_EDGE_WIDTH) {
        sample_width = LINE_CAL_WIDE_LINE_EDGE_WIDTH;
    }

    const uint8_t first =
        (uint8_t)(segment->end - sample_width + 1U);

    return ((float)first + (float)segment->end) * 0.5f;
}

/**
 * @brief 根据当前模式选择需要跟随的黑线位置。
 *
 * 选择规则：
 *
 * 普通循迹：
 * - 始终选择最接近传感器中心的连续黑线。
 *
 * 偏左循迹：
 * - 普通单线且未判定为路口：仍取该线中心，不产生人为左偏；
 * - 检测到两段或更多黑线：选择最左侧线段；
 * - 只有一段但属于宽黑线路口：取该宽线左边缘。
 *
 * 偏右循迹：
 * - 与偏左循迹对称，路口时选择最右侧线或宽线右边缘。
 */
static float Line_cal_select_position(const LineCalSegment *segments,
                                      uint8_t segment_count)
{
    if (segment_count == 0U) {
        return -1.0f;
    }

    switch (line_cal.mode) {
        case LINE_CAL_TRACK_LEFT:
            if (segment_count >= 2U) {
                /* 数组按从左到右顺序生成，第 0 段就是最左侧线。 */
                return segments[0U].center;
            }

            if (line_cal.junction) {
                return Line_cal_select_wide_left_edge(&segments[0U]);
            }

            /* 普通单线阶段仍沿该线中心行驶。 */
            return segments[0U].center;

        case LINE_CAL_TRACK_RIGHT:
            if (segment_count >= 2U) {
                /* 最后一个连续段就是最右侧线。 */
                return segments[segment_count - 1U].center;
            }

            if (line_cal.junction) {
                return Line_cal_select_wide_right_edge(&segments[0U]);
            }

            return segments[0U].center;

        case LINE_CAL_TRACK_CENTER:
        default:
            return Line_cal_select_center_segment(segments, segment_count);
    }
}

/* =========================================================================
 *  公共接口
 * ========================================================================= */

void Line_cal_init(void)
{
    memset(&line_cal, 0, sizeof(line_cal));

    line_cal.mode              = LINE_CAL_TRACK_CENTER;
    line_cal.selected_position = -1.0f;
}

void Line_cal_set_mode(LineCalTrackMode mode)
{
    if ((mode != LINE_CAL_TRACK_CENTER) &&
        (mode != LINE_CAL_TRACK_LEFT) &&
        (mode != LINE_CAL_TRACK_RIGHT)) {
        return;
    }

    if (line_cal.mode != mode) {
        line_cal.mode = mode;
        Line_cal_reset_error_filter();
    }
}

LineCalTrackMode Line_cal_get_mode(void)
{
    return line_cal.mode;
}


float Line_cal_get_error(void)
{
    LineCalSegment segments[LINE_CAL_MAX_SEGMENT_COUNT];

    /* 1. 更新黑线位图、灯数、线段数和路口状态 */
    Line_cal_update_bitmap();

    /*
     * 2. 完全丢线时暂时保持最近一次有效误差。
     * 上层状态机应负责长时间丢线后的停车或重新寻线。
     */
    if(!line_cal.has_line)
    {
        line_cal.selected_position = -1.0f;
        line_cal.raw_error         =
            line_cal.last_valid_error;
        line_cal.filtered_error    =
            line_cal.last_valid_error;

        return line_cal.filtered_error;
    }

    /* 3. 提取所有连续黑线段 */
    const uint8_t segment_count =
        Line_cal_extract_segments(
            line_cal.bitmap,
            segments,
            LINE_CAL_MAX_SEGMENT_COUNT);

    if(segment_count == 0U)
    {
        line_cal.selected_position = -1.0f;
        line_cal.raw_error         =
            line_cal.last_valid_error;
        line_cal.filtered_error    =
            line_cal.last_valid_error;

        return line_cal.filtered_error;
    }

    /*
     * 4. 根据当前模式选线：
     *
     * CENTER：选择最靠近中心的线；
     * LEFT：选择最左侧线；
     * RIGHT：选择最右侧线。
     */
    line_cal.selected_position =
        Line_cal_select_position(
            segments,
            segment_count);

    if(line_cal.selected_position < 0.0f)
    {
        line_cal.raw_error      =
            line_cal.last_valid_error;
        line_cal.filtered_error =
            line_cal.last_valid_error;

        return line_cal.filtered_error;
    }

    /* 5. 将选中的探头位置归一化到-1～+1 */
    line_cal.raw_error =
        (line_cal.selected_position -
         LINE_CAL_SENSOR_CENTER) /
        LINE_CAL_ERROR_SCALE;

    if(line_cal.raw_error > 1.0f)
    {
        line_cal.raw_error = 1.0f;
    }
    else if(line_cal.raw_error < -1.0f)
    {
        line_cal.raw_error = -1.0f;
    }

    /*
     * 6. 路口处理
     *
     * 路口时必须立即使用当前选线误差，
     * 不能调用Line_cal_reset_error_filter()，
     * 因为它会把selected_position和raw_error也清零。
     */
    if(line_cal.junction)
    {
        /* 只清空历史滤波数据 */
        memset(line_cal.error_history,
               0,
               sizeof(line_cal.error_history));

        line_cal.error_history_count = 0U;
        line_cal.error_history_index = 0U;

        /* 直接使用当前左线/右线误差 */
        line_cal.filtered_error =
            line_cal.raw_error;

        line_cal.last_valid_error =
            line_cal.raw_error;
    }
    else
    {
        /* 普通单线路段进行三次误差加权 */
        line_cal.filtered_error =
            Line_cal_filter_error(
                line_cal.raw_error);

        line_cal.last_valid_error =
            line_cal.filtered_error;
    }

    return line_cal.filtered_error;
}



bool Line_cal_is_junction(void)
{
    return line_cal.junction;
}

bool Line_cal_has_line(void)
{
    return line_cal.has_line;
}

uint8_t Line_cal_get_bitmap(void)
{
    return line_cal.bitmap;
}

uint8_t Line_cal_get_led_count(void)
{
    return line_cal.led_count;
}

uint8_t Line_cal_get_line_count(void)
{
    return line_cal.line_count;
}

float Line_cal_get_selected_position(void)
{
    return line_cal.selected_position;
}

void Line_select_pid_param(void)
{
        uint8_t speed = fabs(motor_all.Cspeed);
		if(speed>=15 && speed <20)
		{
			line_pid_param.kp = 6;
			line_pid_param.ki = 0;
			line_pid_param.kd = 0.1;
		}
		else if(speed >=20)
		{
			line_pid_param.kp = 4;
			line_pid_param.ki = 0;
			line_pid_param.kd = 0.1;
		}
		else if(speed<15)
		{
			line_pid_param.kp = 7;
			line_pid_param.ki = 0;
			line_pid_param.kd = 0.1;		
		}

}
