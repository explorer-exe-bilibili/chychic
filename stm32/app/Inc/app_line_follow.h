#ifndef APP_LINE_FOLLOW_H
#define APP_LINE_FOLLOW_H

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
    LINE_FOLLOW_CORNER_APPROACH, /* 检出直角弯候选，低速进弯。 */
    LINE_FOLLOW_CORNER_TURNING   /* 两轮反向转，等待中心探头重新压线。 */
} line_follow_state_t;

/** line_follow_status_t：循迹缓存快照；查询返回副本，不触发新的 GPIO 读取。 */
typedef struct {
    bool enabled;                /* 是否已通过 start 启动。 */
    line_follow_state_t state;   /* 最近一次更新所处的工作状态。 */
    uint8_t raw_levels;          /* 原始电平：bit0～bit4 对应 OUT1～OUT5，1 为高。 */
    uint8_t line_mask;           /* 归一化黑线位图：bit0 最左、bit4 最右，1 为黑线。 */
    uint8_t active_sensor_count; /* 本次检测到黑线的探头数量。 */
    float position_error;        /* 最新有效位置偏差，左正右负，范围 [-2, 2]。 */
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
 * app_line_follow_update：轮询五路输入，生成底盘线速度和角速度目标。
 * dt_ms：本次控制间隔，毫秒，0 时不采样也不更新。返回：无。
 * 在同一主循环先调用本函数，再且仅再调用一次 chassis_update(dt_ms)。
 * 未启动时只更新传感器快照；工作中连续有效新线型确认前保持上一条循迹目标，
 * 多个线段分开时，使用最接近上次确认位置的线段；并列时沿用上次偏差。
 * 行驶中确认单段宽线后慢速直行通过，确认普通线型后恢复转向。
 * 连续全白达到门槛后低速找线，有历史偏差时先按原方向转向，再直行。
 * 找线期间保持行驶，稳定线型恢复后自动继续循迹。
 * 确认单侧直角时按编码器距离进弯、估算转角，中心探头连续压线后恢复循迹。
 */
void app_line_follow_update(uint32_t dt_ms);

/**
 * app_line_follow_get_status：获取调试用缓存快照。
 * status：接收状态的非空指针。返回：成功为 true，空指针返回 false。
 * 所有接口由同一主循环上下文调用；不承诺跨中断的原子快照。
 */
bool app_line_follow_get_status(line_follow_status_t *status);

#endif
