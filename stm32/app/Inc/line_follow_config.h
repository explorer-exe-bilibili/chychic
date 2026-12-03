#ifndef LINE_FOLLOW_CONFIG_H
#define LINE_FOLLOW_CONFIG_H

/*
 * 黑白极性及安装顺序尚未实测，先按 HW-871 常见资料配置。
 * OUT1～OUT5 默认对应车体前进方向看过去的从左到右。
 * #ifndef 允许主机测试用编译参数覆盖这些配置；实际调参可直接修改默认值。
 */
#ifndef LINE_FOLLOW_ACTIVE_LOW
#define LINE_FOLLOW_ACTIVE_LOW 0 /* 1：低电平表示黑线；0：高电平表示黑线。 */
#endif
#ifndef LINE_FOLLOW_REVERSE_SENSOR_ORDER
#define LINE_FOLLOW_REVERSE_SENSOR_ORDER 1 /* OUT1 在最右侧时改为 1。 */
#endif

#ifndef LINE_FOLLOW_STABLE_SAMPLES
#define LINE_FOLLOW_STABLE_SAMPLES 2U /* 相同有效位图连续出现 2 次才采用。 */
#endif
#ifndef LINE_FOLLOW_LOST_CONFIRM_SAMPLES
#define LINE_FOLLOW_LOST_CONFIRM_SAMPLES 3U /* 已在循迹时，连续全白达到此值后开始找线。 */
#endif
#ifndef LINE_FOLLOW_MAX_ACTIVE_SENSORS
#define LINE_FOLLOW_MAX_ACTIVE_SENSORS 3U /* 连续 1～3 路视为正常；更多路为宽线。 */
#endif
#ifndef LINE_FOLLOW_FORWARD_SPEED_MM_S
#define LINE_FOLLOW_FORWARD_SPEED_MM_S 120.0f /* 首版低速前进目标，毫米/秒，需实车标定。 */
#endif
/* 上位机可以用 CMD_LF_SPEED 在运行中改前进速度，这两个值把改动限在安全范围。 */
#ifndef LINE_FOLLOW_SPEED_MIN_MM_S
#define LINE_FOLLOW_SPEED_MIN_MM_S 20.0f
#endif
#ifndef LINE_FOLLOW_SPEED_MAX_MM_S
#define LINE_FOLLOW_SPEED_MAX_MM_S 400.0f
#endif
#ifndef LINE_FOLLOW_WIDE_SPEED_MM_S
#define LINE_FOLLOW_WIDE_SPEED_MM_S 70.0f /* 通过宽线时的车体速度上限，毫米/秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_SPEED_MM_S
#define LINE_FOLLOW_SEARCH_SPEED_MM_S 70.0f /* 丢线找线时的车体速度上限，毫米/秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_TURN_RAD_S
#define LINE_FOLLOW_SEARCH_TURN_RAD_S 0.45f /* 找线时的转向角速度幅值，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_TURN_MS
#define LINE_FOLLOW_SEARCH_TURN_MS 350U /* 按上次偏差方向转向的时长，之后继续直行找线，毫秒。 */
#endif
#ifndef LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM
#define LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM 58.0f /* 探头到驱动轮轴线的距离，毫米，需按实物填写。 */
#endif
#ifndef LINE_FOLLOW_CORNER_DETECT_MS
#define LINE_FOLLOW_CORNER_DETECT_MS 200U /* 从居中到确认单侧拐点的最长时间，毫秒。 */
#endif
#ifndef LINE_FOLLOW_CORNER_APPROACH_TIMEOUT_MS
#define LINE_FOLLOW_CORNER_APPROACH_TIMEOUT_MS 1200U /* 进弯未走够距离时退回找线，毫秒。 */
#endif
#ifndef LINE_FOLLOW_CORNER_TURN_TIMEOUT_MS
#define LINE_FOLLOW_CORNER_TURN_TIMEOUT_MS 2200U /* 编码器未走够角度时退回找线，毫秒。 */
#endif
#ifndef LINE_FOLLOW_CORNER_REACQUIRE_RAD
#define LINE_FOLLOW_CORNER_REACQUIRE_RAD 0.96f /* 约 55 度后才允许中间探头确认新线。 */
#endif
#ifndef LINE_FOLLOW_CORNER_MAX_TURN_RAD
#define LINE_FOLLOW_CORNER_MAX_TURN_RAD 2.01f /* 单次转角上限约 115 度。 */
#endif
#ifndef LINE_FOLLOW_STEERING_KP_RAD_S
#define LINE_FOLLOW_STEERING_KP_RAD_S 1.0f /* 每单位位置偏差对应的角速度，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S
#define LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S 1.2f /* 转向角速度限幅，弧度/秒。 */
#endif
/*
 * 循迹整定时，可定义 LINE_FOLLOW_STEERING_PID_GAINS，使用带 .kp、.ki、.kd 的
 * pid_gains_t 初始化列表。误差为传感器位置偏差，输出为弧度/秒。
 * 该宏未定义时，沿用 LINE_FOLLOW_STEERING_KP_RAD_S 的比例转向。
 */
#ifndef LINE_FOLLOW_STEERING_PID_GAINS
#define LINE_FOLLOW_STEERING_PID_GAINS { .kp = 0.6f, .ki = 0.0f, .kd = 0.0f }
#endif

#endif
