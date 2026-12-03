#include "app_line_follow.h"
#include "bsp_line_sensor.h"
#include "chassis.h"
#include "chassis_config.h"
#include "line_follow_config.h"
#include "motor_speed.h"
#include "pid.h"
#include <math.h>
#include <stddef.h>

_Static_assert(LINE_FOLLOW_ACTIVE_LOW == 0 || LINE_FOLLOW_ACTIVE_LOW == 1,
               "LINE_FOLLOW_ACTIVE_LOW must be 0 or 1");
_Static_assert(LINE_FOLLOW_REVERSE_SENSOR_ORDER == 0 || LINE_FOLLOW_REVERSE_SENSOR_ORDER == 1,
               "LINE_FOLLOW_REVERSE_SENSOR_ORDER must be 0 or 1");
_Static_assert(LINE_FOLLOW_STABLE_SAMPLES > 0U && LINE_FOLLOW_STABLE_SAMPLES <= UINT8_MAX,
               "LINE_FOLLOW_STABLE_SAMPLES must be in [1, 255]");
_Static_assert(LINE_FOLLOW_LOST_CONFIRM_SAMPLES > 0U &&
                   LINE_FOLLOW_LOST_CONFIRM_SAMPLES <= UINT8_MAX,
               "LINE_FOLLOW_LOST_CONFIRM_SAMPLES must be in [1, 255]");
_Static_assert(LINE_FOLLOW_SEARCH_TURN_MS > 0U, "Line search turn duration must be positive");
_Static_assert(LINE_FOLLOW_MAX_ACTIVE_SENSORS > 0U &&
                   LINE_FOLLOW_MAX_ACTIVE_SENSORS <= LINE_SENSOR_COUNT,
               "LINE_FOLLOW_MAX_ACTIVE_SENSORS must be in [1, 5]");

/* follow_status：模块私有状态；enabled 默认 false，上电不自动运动。 */
static line_follow_status_t follow_status;
/* candidate_line_mask / stable_samples：当前待确认线型及其连续出现次数。 */
static uint8_t candidate_line_mask;
static uint8_t stable_samples;
static uint8_t invalid_samples; /* 已在循迹时连续出现的全白样本数。 */
static float last_tracking_error; /* 上次生成转向目标时确认的位置偏差。 */
static uint32_t search_turn_remaining_ms; /* 本次找线剩余的转向时间，毫秒。 */
/* forward_speed_mm_s：循迹前进速度目标，默认取宏，运行中可由上位机改。 */
static float forward_speed_mm_s = LINE_FOLLOW_FORWARD_SPEED_MM_S;
enum {
    LINE_OUTER_LEFT_MASK = 1U << 0,
    LINE_LEFT_MASK = LINE_OUTER_LEFT_MASK | (1U << 1),
    LINE_CENTER_MASK = 1U << 2,
    LINE_OUTER_RIGHT_MASK = 1U << 4,
    LINE_RIGHT_MASK = (1U << 3) | LINE_OUTER_RIGHT_MASK,
    LINE_OUTER_MASK = LINE_OUTER_LEFT_MASK | LINE_OUTER_RIGHT_MASK,
};

/** corner：当前的弯口检测和动作进度。 */
static struct {
    uint32_t remaining_ms;      /* 当前检测、进弯或转向阶段的剩余时间。 */
    int8_t direction;           /* +1 左转，-1 右转，0 表示尚未确定方向。 */
    uint8_t edge_samples;       /* 同一外探头连续压线的样本数，达到门槛后保留。 */
    bool side_span;             /* 外探头压线时曾有其他探头同时压线。 */
    uint8_t center_samples;     /* 检测时计数中间脱线，转向时计数中间重新压线。 */
    float edge_distance_mm;     /* 首次看到侧边线时的车体里程。 */
    float pivot_difference_mm;  /* 开始旋转时的右轮里程减左轮里程。 */
} corner;

/* sensor_weights：左正右负，与 chassis 的逆时针正角速度约定一致。 */
static const float sensor_weights[LINE_SENSOR_COUNT] = {2.0f, 1.0f, 0.0f, -1.0f, -2.0f};

#ifdef LINE_FOLLOW_STEERING_PID_GAINS
/* steering_pid_gains / steering_pid_state：循迹转向增益和计算历史。 */
static const pid_gains_t steering_pid_gains = LINE_FOLLOW_STEERING_PID_GAINS;
static pid_state_t steering_pid_state;
/* steering_elapsed_s：距上一次 PID 更新的时间，包含保持上一目标的周期。 */
static float steering_elapsed_s;
#endif

/**
 * line_follow_normalize：将 OUT 原始电平转换为从左到右的黑线位图。
 * raw_levels：OUT1～OUT5 原始位图。返回：bit0 最左、bit4 最右，1 表示黑线。
 */
static uint8_t line_follow_normalize(uint8_t raw_levels) {
    uint8_t active_mask = raw_levels & LINE_SENSOR_MASK;
    if (LINE_FOLLOW_ACTIVE_LOW) {
        active_mask = (uint8_t)(~active_mask) & LINE_SENSOR_MASK;
    }
    if (!LINE_FOLLOW_REVERSE_SENSOR_ORDER) {
        return active_mask;
    }
    uint8_t reversed_mask = 0U; /* 反转后按车体左到右排列的黑线位图。 */
    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        if ((active_mask & (1U << sensor_index)) != 0U) {
            reversed_mask |= (uint8_t)(1U << (LINE_SENSOR_COUNT - 1U - sensor_index));
        }
    }
    return reversed_mask;
}

/**
 * line_follow_select_segments：按参考位置挑选最近的线段。
 * line_mask 是归一化探头位图，reference_error 是上次确认的偏差，初次捕获时为 0。
 * position_error 接收选中线段的中心偏差；遇到并列时沿用参考偏差。
 * 返回参与此次确认的探头位图，并列的线段合在同一位图中。
 */
static uint8_t line_follow_select_segments(uint8_t line_mask, float reference_error,
                                          float *position_error) {
    float nearest_distance = INFINITY;
    uint8_t selected_mask = 0U;
    unsigned int sensor_index = 0U;
    while (sensor_index < LINE_SENSOR_COUNT) {
        if ((line_mask & (1U << sensor_index)) == 0U) {
            ++sensor_index;
            continue;
        }
        unsigned int first_sensor = sensor_index;
        uint8_t segment_mask = 0U;
        do {
            segment_mask |= (uint8_t)(1U << sensor_index);
            ++sensor_index;
        } while (sensor_index < LINE_SENSOR_COUNT && (line_mask & (1U << sensor_index)) != 0U);

        /* 探头权重等间距，一段连续探头的中心是首尾权重的平均值。 */
        float segment_error =
            (sensor_weights[first_sensor] + sensor_weights[sensor_index - 1U]) * 0.5f;
        float distance = fabsf(segment_error - reference_error);
        if (distance < nearest_distance) {
            nearest_distance = distance;
            selected_mask = segment_mask;
            *position_error = segment_error;
        } else if (distance == nearest_distance) {
            selected_mask |= segment_mask;
            *position_error = reference_error;
        }
    }
    return selected_mask;
}

/** line_follow_clear_corner：清空弯口确认和动作计时。参数及返回：无。 */
static void line_follow_clear_corner(void) {
    corner.remaining_ms = 0U;
    corner.direction = 0;
    corner.edge_samples = 0U;
    corner.side_span = false;
    corner.center_samples = 0U;
}

/** line_follow_reset_tracking：清除线型确认、找线和转向历史。参数及返回：无。 */
static void line_follow_reset_tracking(void) {
    candidate_line_mask = 0U;
    stable_samples = 0U;
    invalid_samples = 0U;
    last_tracking_error = 0.0f;
    search_turn_remaining_ms = 0U;
    line_follow_clear_corner();
    follow_status.position_error = 0.0f;
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    pid_reset(&steering_pid_state);
    steering_elapsed_s = 0.0f;
#endif
}

/**
 * line_follow_set_command：记录循迹状态并设置底盘目标。
 * state 为循迹状态，speed_mm_s 和 turn_rad_s 分别为线速度和角速度。返回：无。
 */
static void line_follow_set_command(line_follow_state_t state, float speed_mm_s, float turn_rad_s) {
    follow_status.state = state;
    follow_status.linear_speed_mm_s = speed_mm_s;
    follow_status.angular_speed_rad_s = turn_rad_s;
    chassis_set_velocity(speed_mm_s, turn_rad_s);
}

/** line_follow_start_search：按上次偏差方向低速找线。参数及返回：无。 */
static void line_follow_start_search(void) {
    line_follow_clear_corner();
    invalid_samples = 0U;
    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
    float turn_rad_s = 0.0f;
    if (last_tracking_error != 0.0f) {
        float turn_limit = 2.0f * speed_mm_s / CHASSIS_TRACK_WIDTH_MM;
        turn_rad_s = fminf(LINE_FOLLOW_SEARCH_TURN_RAD_S, LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
        turn_rad_s = copysignf(fminf(turn_rad_s, turn_limit), last_tracking_error);
        search_turn_remaining_ms = LINE_FOLLOW_SEARCH_TURN_MS;
    }
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    pid_reset(&steering_pid_state);
    steering_elapsed_s = 0.0f;
#endif
    line_follow_set_command(LINE_FOLLOW_SEARCHING, speed_mm_s, turn_rad_s);
}

/**
 * line_follow_detect_corner：用中间压线、单侧外探头和中间脱线的顺序确认弯口。
 * dt_ms 为采样间隔。进入低速进弯时返回 true。
 */
static bool line_follow_detect_corner(uint32_t dt_ms) {
    uint8_t mask = follow_status.line_mask;
    uint8_t outer = mask & LINE_OUTER_MASK;
    bool center_active = (mask & LINE_CENTER_MASK) != 0U;
    if (center_active && outer == 0U) {
        line_follow_clear_corner();
        corner.remaining_ms = LINE_FOLLOW_CORNER_DETECT_MS;
        return false;
    }
    if (dt_ms >= corner.remaining_ms || outer == LINE_OUTER_MASK) {
        line_follow_clear_corner();
        return false;
    }
    corner.remaining_ms -= dt_ms;

    if (outer != 0U) {
        int8_t direction = outer == LINE_OUTER_LEFT_MASK ? 1 : -1;
        if (corner.direction != 0 && corner.direction != direction) {
            line_follow_clear_corner();
            return false;
        }
        if (corner.edge_samples == 0U) {
            corner.direction = direction;
            corner.edge_distance_mm = 0.5f * (motor_speed_get_distance_mm(MOTOR_LEFT) +
                                              motor_speed_get_distance_mm(MOTOR_RIGHT));
        }
        if (corner.edge_samples < LINE_FOLLOW_STABLE_SAMPLES) {
            ++corner.edge_samples;
        }
        corner.side_span |= mask != outer;
    } else if (corner.edge_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        /* 外探头偶发信号消失，保留居中时间窗以继续观察。 */
        corner.edge_samples = 0U;
        corner.direction = 0;
        corner.side_span = false;
        return false;
    }

    uint8_t opposite_side = corner.direction > 0 ? LINE_RIGHT_MASK : LINE_LEFT_MASK;
    if ((mask & opposite_side) != 0U) {
        line_follow_clear_corner();
        return false;
    }
    if (center_active || corner.edge_samples < LINE_FOLLOW_STABLE_SAMPLES ||
        (!corner.side_span && mask != 0U)) {
        /* 只有孤立外探头时，等到全白才确认，避免普通偏线触发直角转向。 */
        corner.center_samples = 0U;
        return false;
    }
    if (++corner.center_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        return false;
    }

    corner.remaining_ms = LINE_FOLLOW_CORNER_APPROACH_TIMEOUT_MS;
    corner.center_samples = 0U;
    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
    line_follow_set_command(LINE_FOLLOW_CORNER_APPROACH, speed_mm_s, 0.0f);
    return true;
}

/**
 * line_follow_update_corner：从缓存里程推进弯口动作。
 * dt_ms 为采样间隔。正在进弯、转向或已转入找线时返回 true。
 * 接到新线时恢复低速直行并返回 false，让本周期开始重新捕获。
 */
static bool line_follow_update_corner(uint32_t dt_ms) {
    float left_mm = motor_speed_get_distance_mm(MOTOR_LEFT);
    float right_mm = motor_speed_get_distance_mm(MOTOR_RIGHT);
    if (follow_status.state == LINE_FOLLOW_CORNER_APPROACH) {
        float travel_mm = 0.5f * (left_mm + right_mm) - corner.edge_distance_mm;
        if (travel_mm >= LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM) {
            corner.pivot_difference_mm = right_mm - left_mm;
            corner.remaining_ms = LINE_FOLLOW_CORNER_TURN_TIMEOUT_MS;
            line_follow_set_command(LINE_FOLLOW_CORNER_TURNING, 0.0f,
                                    corner.direction * LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
            return true;
        }
    } else {
        float angle_rad = corner.direction * (right_mm - left_mm - corner.pivot_difference_mm) /
                          CHASSIS_TRACK_WIDTH_MM;
        uint8_t center_and_outer = follow_status.line_mask & (LINE_CENTER_MASK | LINE_OUTER_MASK);
        if (angle_rad >= LINE_FOLLOW_CORNER_REACQUIRE_RAD && center_and_outer == LINE_CENTER_MASK) {
            if (++corner.center_samples >= LINE_FOLLOW_STABLE_SAMPLES) {
                app_line_follow_start();
                return false;
            }
        } else {
            corner.center_samples = 0U;
        }
        if (angle_rad >= LINE_FOLLOW_CORNER_MAX_TURN_RAD) {
            corner.remaining_ms = 0U;
        }
    }

    if (dt_ms >= corner.remaining_ms) {
        line_follow_reset_tracking();
        line_follow_start_search();
    } else {
        corner.remaining_ms -= dt_ms;
    }
    return true;
}

void app_line_follow_init(void) {
    follow_status = (line_follow_status_t){0};
    app_line_follow_stop();
}

void app_line_follow_set_speed(float speed_mm_s) {
    /* NaN 用区间的否定写法一并挡掉；越界一律忽略，保持上一次的值。 */
    if (!(speed_mm_s >= LINE_FOLLOW_SPEED_MIN_MM_S && speed_mm_s <= LINE_FOLLOW_SPEED_MAX_MM_S)) {
        return;
    }
    forward_speed_mm_s = speed_mm_s;
}

float app_line_follow_get_speed(void) {
    return forward_speed_mm_s;
}
void app_line_follow_start(void) {
    follow_status.enabled = true;
    line_follow_reset_tracking();
    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
    line_follow_set_command(LINE_FOLLOW_ACQUIRING, speed_mm_s, 0.0f);
}

void app_line_follow_stop(void) {
    follow_status.enabled = false;
    line_follow_reset_tracking();
    follow_status.state = LINE_FOLLOW_DISABLED;
    follow_status.linear_speed_mm_s = 0.0f;
    follow_status.angular_speed_rad_s = 0.0f;
    chassis_stop();
}

void app_line_follow_update(uint32_t dt_ms)
{
    if (dt_ms == 0U) {
        return;
    }
    follow_status.raw_levels = bsp_line_sensor_read_raw();
    follow_status.line_mask = line_follow_normalize(follow_status.raw_levels);
    follow_status.active_sensor_count = 0U;

    float weighted_position_sum = 0.0f;  /* 检测到黑线的探头权重之和。 */
    uint8_t line_segment_count = 0U;     /* 相邻黑线探头算一段，分开的黑线算多段。 */
    bool previous_sensor_active = false; /* 前一只探头是否识别到黑线。 */
    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        bool sensor_active = (follow_status.line_mask & (1U << sensor_index)) != 0U;
        if (sensor_active) {
            ++follow_status.active_sensor_count;
            weighted_position_sum += sensor_weights[sensor_index];
            if (!previous_sensor_active) {
                ++line_segment_count;
            }
        }
        previous_sensor_active = sensor_active;
    }

    /* 禁用时仍采样供调试，但不抢占手动 chassis_set_velocity 设置的目标。 */
    if (!follow_status.enabled) {
        follow_status.state = LINE_FOLLOW_DISABLED;
        return;
    }
    if ((follow_status.state == LINE_FOLLOW_CORNER_APPROACH ||
         follow_status.state == LINE_FOLLOW_CORNER_TURNING) &&
        line_follow_update_corner(dt_ms)) {
        return;
    }
    if ((follow_status.state == LINE_FOLLOW_ACQUIRING ||
         follow_status.state == LINE_FOLLOW_TRACKING) &&
        line_follow_detect_corner(dt_ms)) {
        return;
    }
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    float dt_s = (float)dt_ms / 1000.0f;
    steering_elapsed_s += dt_s;
#endif

    bool has_line = follow_status.active_sensor_count != 0U;
    bool wide_line = line_segment_count == 1U &&
                     follow_status.active_sensor_count > LINE_FOLLOW_MAX_ACTIVE_SENSORS;
    bool tracking = follow_status.state == LINE_FOLLOW_TRACKING;
    if (search_turn_remaining_ms != 0U) {
        if (dt_ms < search_turn_remaining_ms) {
            search_turn_remaining_ms -= dt_ms;
        } else {
            /* 转向阶段结束后继续低速直行，直到重新确认线型。 */
            search_turn_remaining_ms = 0U;
            line_follow_set_command(LINE_FOLLOW_SEARCHING, follow_status.linear_speed_mm_s, 0.0f);
        }
    }
    if (!has_line) {
        stable_samples = 0U;
        if ((tracking && ++invalid_samples >= LINE_FOLLOW_LOST_CONFIRM_SAMPLES) ||
            follow_status.state == LINE_FOLLOW_ACQUIRING) {
            line_follow_start_search();
        }
        return;
    }
    invalid_samples = 0U;
    uint8_t control_line_mask = follow_status.line_mask;
    if (wide_line) {
        /* 四路宽线与五路宽线按同类确认；保留最后能确认方向的偏差。 */
        control_line_mask = LINE_SENSOR_MASK;
        follow_status.position_error = last_tracking_error;
    } else if (line_segment_count > 1U) {
        control_line_mask = line_follow_select_segments(follow_status.line_mask,
                                                      last_tracking_error,
                                                      &follow_status.position_error);
    } else {
        follow_status.position_error =
            weighted_position_sum / (float)follow_status.active_sensor_count;
    }

    if (control_line_mask != candidate_line_mask) {
        candidate_line_mask = control_line_mask;
        stable_samples = 1U;
    } else if (stable_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        ++stable_samples;
    }
    if (stable_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        /* 保持当前行驶目标，直至新线型确认。 */
        return;
    }

    if (wide_line) {
        search_turn_remaining_ms = 0U;
        float speed_mm_s = fminf(LINE_FOLLOW_WIDE_SPEED_MM_S, forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
        pid_reset(&steering_pid_state);
        steering_elapsed_s = 0.0f;
#endif
        line_follow_set_command(LINE_FOLLOW_TRACKING, speed_mm_s, 0.0f);
        return;
    }

    float angular_speed_rad_s;
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    /* 首次捕获从当前采样周期起积分；循迹中计入等待线型确认的周期。 */
    float control_dt_s = follow_status.state == LINE_FOLLOW_TRACKING ? steering_elapsed_s : dt_s;
    steering_elapsed_s = 0.0f;
    if (!pid_step(&steering_pid_state, &steering_pid_gains, follow_status.position_error,
                  control_dt_s, 0.0f, -LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S,
                  LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S, &angular_speed_rad_s)) {
        /* PID 计算失败时保持上一条有效行驶目标。 */
        return;
    }
#else
    angular_speed_rad_s = follow_status.position_error * LINE_FOLLOW_STEERING_KP_RAD_S;
    if (angular_speed_rad_s > LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S) {
        angular_speed_rad_s = LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S;
    } else if (angular_speed_rad_s < -LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S) {
        angular_speed_rad_s = -LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S;
    }
#endif
    last_tracking_error = follow_status.position_error;
    search_turn_remaining_ms = 0U;
    /* 测速、斜坡和 PWM 仍由主循环的 chassis_update 完成。 */
    line_follow_set_command(LINE_FOLLOW_TRACKING, forward_speed_mm_s,
                            angular_speed_rad_s);
}

bool app_line_follow_get_status(line_follow_status_t *status) {
    if (status == NULL) {
        return false;
    }
    *status = follow_status;
    return true;/* 复制状态副本，避免外部直接修改。 */
}
