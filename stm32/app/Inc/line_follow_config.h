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
#define LINE_FOLLOW_STABLE_SAMPLES 2U /* 兼容旧配置：典型 10ms 周期下通道确认对应的拍数参考。 */
#endif
#ifndef LINE_FOLLOW_CHANNEL_FILTER_TAU_MS
#define LINE_FOLLOW_CHANNEL_FILTER_TAU_MS 10.0f /* 单路置信度一阶低通时间常数，毫秒；0 为不平滑。 */
#endif
#ifndef LINE_FOLLOW_CHANNEL_ON_THRESHOLD
#define LINE_FOLLOW_CHANNEL_ON_THRESHOLD 0.65f /* 单路置信度达到此高阈值才判为黑线（迟滞上限）。 */
#endif
#ifndef LINE_FOLLOW_CHANNEL_OFF_THRESHOLD
#define LINE_FOLLOW_CHANNEL_OFF_THRESHOLD 0.35f /* 单路置信度低于此低阈值才判为白底（迟滞下限）。 */
#endif
#ifndef LINE_FOLLOW_ERROR_FILTER_TAU_MS
#define LINE_FOLLOW_ERROR_FILTER_TAU_MS 15.0f /* 位置偏差一阶低通时间常数，毫秒；0 为不平滑。 */
#endif
#ifndef LINE_FOLLOW_MAX_ERROR_STEP
#define LINE_FOLLOW_MAX_ERROR_STEP 1.0f /* 单个正常控制周期允许的最大偏差跳变幅值。 */
#endif
#ifndef LINE_FOLLOW_LOST_CONFIRM_SAMPLES
#define LINE_FOLLOW_LOST_CONFIRM_SAMPLES 3U /* 已在循迹时，滤波后全白达到此拍数后开始找线。 */
#endif
#ifndef LINE_FOLLOW_LOST_CONFIRM_MS
#define LINE_FOLLOW_LOST_CONFIRM_MS                                                                \
    (LINE_FOLLOW_LOST_CONFIRM_SAMPLES * CHASSIS_CONTROL_PERIOD_MS) /* 丢线漏桶触发找线的累计时间，毫秒。 */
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
#define LINE_FOLLOW_SEARCH_TURN_RAD_S 0.35f /* 找线时的角速度幅值，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_STRAIGHT_MS
#define LINE_FOLLOW_SEARCH_STRAIGHT_MS 200U /* 丢线后先直行跨过短缺口，毫秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_TURN_MS
#define LINE_FOLLOW_SEARCH_TURN_MS 350U /* 左右扫线的基本时间，毫秒。 */
#endif
#ifndef LINE_FOLLOW_SEARCH_TIMEOUT_MS
#define LINE_FOLLOW_SEARCH_TIMEOUT_MS (\
     LINE_FOLLOW_SEARCH_STRAIGHT_MS + 4U * LINE_FOLLOW_SEARCH_TURN_MS)
#endif
#ifndef LINE_FOLLOW_SEARCH_MIN_TURN_ERROR
#define LINE_FOLLOW_SEARCH_MIN_TURN_ERROR 0.5f /* 超过此幅值的已确认偏差按符号决定第一段扫线方向。 */
#endif
#ifndef LINE_FOLLOW_STEERING_KP_RAD_S
#define LINE_FOLLOW_STEERING_KP_RAD_S 1.0f /* 每单位位置偏差对应的角速度，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S
#define LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S 1.2f /* 转向角速度限幅，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_STRONG_TURN_ERROR
#define LINE_FOLLOW_STRONG_TURN_ERROR 1.0f /* 次外侧单探头也需要确认。 */
#endif
#ifndef LINE_FOLLOW_STRONG_TURN_CONFIRM_MS
#define LINE_FOLLOW_STRONG_TURN_CONFIRM_MS 50U /* 同侧大偏差的持续确认时间，毫秒。 */
#endif
#ifndef LINE_FOLLOW_PENDING_SPEED_MM_S
#define LINE_FOLLOW_PENDING_SPEED_MM_S 100.0f /* 大转向待确认时的车速上限，毫米/秒。 */
#endif
#ifndef LINE_FOLLOW_PENDING_TURN_RAD_S
#define LINE_FOLLOW_PENDING_TURN_RAD_S 0.35f /* 大转向待确认时的角速度上限，弧度/秒。 */
#endif
#ifndef LINE_FOLLOW_STRONG_TURN_SLEW_RAD_S2
#define LINE_FOLLOW_STRONG_TURN_SLEW_RAD_S2 12.0f /* 循迹角速度斜坡，弧度/秒²。 */
#endif
#ifndef LINE_FOLLOW_MIN_INNER_SPEED_FRACTION
#define LINE_FOLLOW_MIN_INNER_SPEED_FRACTION 0.4f /* 循迹和找线时内轮至少为车体速度的此比例。 */
#endif
/*
 * 循迹整定时，可定义 LINE_FOLLOW_STEERING_PID_GAINS，使用带 .kp、.ki、.kd 的
 * pid_gains_t 初始化列表。误差为传感器位置偏差，输出为弧度/秒。
 * 该宏未定义时，沿用 LINE_FOLLOW_STEERING_KP_RAD_S 的比例转向。
 */
#ifndef LINE_FOLLOW_STEERING_PID_GAINS
#define LINE_FOLLOW_STEERING_PID_GAINS { .kp = 1.0f, .ki = 0.0f, .kd = 0.0f }
#endif

#endif
