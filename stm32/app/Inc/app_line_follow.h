#ifndef APP_LINE_FOLLOW_H
#define APP_LINE_FOLLOW_H

#include "bsp_line_sensor.h"
#include <stdbool.h>
#include <stdint.h>

/** line_follow_state_t：循迹当前状态，用于调试识别结果和行驶方式。 */
typedef enum {
    LINE_FOLLOW_DISABLED = 0, /* 未启动；周期采样继续，但不覆盖手动底盘指令。 */
    LINE_FOLLOW_ACQUIRING,    /* 低速直行，等待首个稳定线型。 */
    LINE_FOLLOW_TRACKING,     /* 正常循迹、宽线慢行或短暂丢线时维持上一目标。 */
    LINE_FOLLOW_LOST,         /* 旧版丢线停车状态，保留协议值。 */
    LINE_FOLLOW_WIDE_LINE,    /* 旧版宽线等待状态，保留协议值。 */
    LINE_FOLLOW_AMBIGUOUS,   /* 旧版多线段停车状态，保留协议值。 */
    LINE_FOLLOW_SEARCHING,   /* 已确认丢线，正在低速找线。 */
} line_follow_state_t;

/** line_follow_status_t：循迹缓存快照；查询返回副本，不触发新的 GPIO 读取。 */
typedef struct {
    bool enabled;                /* 是否已通过 start 启动。 */
    line_follow_state_t state;   /* 最近一次更新所处的工作状态。 */
    uint8_t raw_levels;          /* 最近一次原始电平：bit0～bit4 对应 OUT1～OUT5，1 为高。 */
    uint8_t raw_line_mask;       /* 最近一次未滤波的归一化黑线位图：bit0 最左、bit4 最右。 */
    uint8_t line_mask;           /* 经通道滤波后的黑线位图：bit0 最左、bit4 最右，1 为黑线。 */
    uint8_t active_sensor_count; /* 滤波后检测到黑线的探头数量。 */
    uint8_t oversample_count;    /* 本控制周期实际累加的过采样次数。 */
    uint8_t channel_confidence_pct[LINE_SENSOR_COUNT]; /* 各路滤波置信度百分比，0～100，左到右。 */
    float position_error;        /* 平滑后的有效位置偏差，左正右负，范围 [-2, 2]。 */
    float linear_speed_mm_s;     /* 最近下发的车体线速度目标，毫米/秒。 */
    float angular_speed_rad_s;   /* 最近下发的车体角速度目标，弧度/秒，左转为正。 */
} line_follow_status_t;

/**
 * app_line_follow_init：清零循迹状态，默认不启动，并请求底盘停住。
 * 参数：无。返回：无。应在 chassis_init 成功后调用。
 */
void app_line_follow_init(void);

/**
 * app_line_follow_start：清除识别历史并低速直行，等待稳定线型。
 * 参数：无。返回：无。调用一次即可；丢线等状态恢复为有效线型后会自动重新捕获。
 */
void app_line_follow_start(void);

/**
 * app_line_follow_stop：退出循迹并清零底盘指令。
 * 参数：无。返回：无。退出后可重新使用手动底盘指令。
 */
void app_line_follow_stop(void);

/**
 * app_line_follow_set_speed：运行中修改循迹前进速度目标。
 * speed_mm_s：毫米/秒，超出 [LINE_FOLLOW_SPEED_MIN_MM_S, LINE_FOLLOW_SPEED_MAX_MM_S]
 *             或为 NaN 时忽略本次设置，保持上一次的值。返回：无。
 * 只影响「正常循迹」的前进速度；过宽线和找线仍然用各自的上限做钳位。
 */
void app_line_follow_set_speed(float speed_mm_s);

/**
 * app_line_follow_get_speed：读取当前循迹前进速度目标。
 * 参数：无。返回：毫米/秒。
 */
float app_line_follow_get_speed(void);

/**
 * app_line_follow_sample：采集一次五路原始电平并累加到当前控制周期的过采样窗口。
 * 参数：无。返回：无。
 * 仅做整数和位运算，适合在主循环每 1ms 调用一次；
 * 若本控制周期内尚未调用，app_line_follow_update 会自动回退为即时读取一次。
 */
void app_line_follow_sample(void);

/**
 * app_line_follow_update：结算过采样窗口并执行通道滤波，生成底盘线速度和角速度目标。
 * dt_ms：本次控制间隔，毫秒，0 时不采样也不更新。返回：无。
 * 在同一主循环先调用本函数，再且仅再调用一次 chassis_update(dt_ms)。
 * 未启动时仍更新原始与滤波快照，但不覆盖手动底盘指令。
 * 每路传感器独立维护低通置信度与施密特迟滞，避免相邻探头抖动卡死转向；
 * 选中线段后按通道置信度计算软加权质心，并对位置偏差做跳变限幅与低通平滑。
 * 大偏差确认与丢线确认均采用漏桶衰减机制，防止单帧颠簸毛刺打断确认或误触发找线。
 */
void app_line_follow_update(uint32_t dt_ms);

/**
 * app_line_follow_get_status：获取调试用缓存快照。
 * status：接收状态的非空指针。返回：成功为 true，空指针返回 false。
 * 所有接口由同一主循环上下文调用；不承诺跨中断的原子快照。
 */
bool app_line_follow_get_status(line_follow_status_t *status);

#endif
