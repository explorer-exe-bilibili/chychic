#include "app_line_follow.h"
#include "bsp_line_sensor.h"
#include "chassis.h"
#include "chassis_config.h"
#include "line_follow_config.h"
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
_Static_assert(LINE_FOLLOW_SEARCH_TIMEOUT_MS >
                   LINE_FOLLOW_SEARCH_STRAIGHT_MS + LINE_FOLLOW_SEARCH_TURN_MS,
               "Line search timeout must allow scanning both sides");
_Static_assert(LINE_FOLLOW_STRONG_TURN_CONFIRM_MS > 0U,
               "Strong turn confirmation must be positive");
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
static int strong_turn_direction; /* 正数为左、负数为右、零为无大偏差。 */
static uint32_t strong_turn_elapsed_ms; /* 连续同侧大偏差的累计确认时间。 */
static uint32_t search_remaining_ms; /* 本次找线剩余的总时间，毫秒。 */
/* forward_speed_mm_s：循迹前进速度目标，默认取宏，运行中可由上位机改。 */
static float forward_speed_mm_s = LINE_FOLLOW_FORWARD_SPEED_MM_S;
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

/**
 * line_follow_strong_turn_pending：更新同侧大偏差的确认时间。
 * direction 为大偏差方向，0 表示打断确认；step_ms 为本次可计入的采样时间。
 * 返回：有大偏差且确认尚未完成时为 true。
 */
static bool line_follow_strong_turn_pending(int direction, uint32_t step_ms) {
    if (direction != strong_turn_direction) {
        strong_turn_direction = direction;
        strong_turn_elapsed_ms = 0U;
    } else if (direction != 0) {
        uint32_t remaining_ms = LINE_FOLLOW_STRONG_TURN_CONFIRM_MS - strong_turn_elapsed_ms;
        strong_turn_elapsed_ms += step_ms < remaining_ms ? step_ms : remaining_ms;
    }
    return direction != 0 && strong_turn_elapsed_ms < LINE_FOLLOW_STRONG_TURN_CONFIRM_MS;
}

/**
 * line_follow_ramp_turn：从上次角速度向 requested_rad_s 推进，再应用当前安全限幅。
 * limit_rad_s 为角速度幅值上限，step_ms 为本次可计入的采样时间。返回：新的角速度。
 */
static float line_follow_ramp_turn(float requested_rad_s, float limit_rad_s, uint32_t step_ms) {
    float previous_rad_s = follow_status.angular_speed_rad_s;
    float delta_limit_rad_s = LINE_FOLLOW_STRONG_TURN_SLEW_RAD_S2 * (float)step_ms / 1000.0f;
    float delta_rad_s =
        fmaxf(-delta_limit_rad_s, fminf(delta_limit_rad_s, requested_rad_s - previous_rad_s));
    return fmaxf(-limit_rad_s, fminf(limit_rad_s, previous_rad_s + delta_rad_s));
}

/** line_follow_turn_limit：按车体速度 speed_mm_s 计算内轮限速对应的角速度上限。 */
static float line_follow_turn_limit(float speed_mm_s) {
    float turn_limit_rad_s =
        2.0f * speed_mm_s * (1.0f - LINE_FOLLOW_MIN_INNER_SPEED_FRACTION) /
        CHASSIS_TRACK_WIDTH_MM;
    return fminf(turn_limit_rad_s, LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
}

/** line_follow_isolated_outer：mask 为归一化线型；仅有一只最外侧探头有效时返回 true。 */
static bool line_follow_isolated_outer(uint8_t mask) {
    return mask == 0x01U || mask == (1U << (LINE_SENSOR_COUNT - 1U));
}

/** line_follow_reset_tracking：清除线型确认、找线和转向历史。参数及返回：无。 */
static void line_follow_reset_tracking(void) {
    candidate_line_mask = 0U;
    stable_samples = 0U;
    invalid_samples = 0U;
    last_tracking_error = 0.0f;
    strong_turn_direction = 0;
    strong_turn_elapsed_ms = 0U;
    search_remaining_ms = 0U;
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

/** line_follow_start_search：低速直行开始找线。参数及返回：无。 */
static void line_follow_start_search(void) {
    invalid_samples = 0U;
    search_remaining_ms = LINE_FOLLOW_SEARCH_TIMEOUT_MS;
    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    pid_reset(&steering_pid_state);
    steering_elapsed_s = 0.0f;
#endif
    line_follow_set_command(LINE_FOLLOW_SEARCHING, speed_mm_s, 0.0f);
}

/**
 * line_follow_update_search：推进低速扫线，超时停车。
 * dt_ms 为找线计时增量，turn_step_ms 为本次角速度斜坡可计入的时间。返回：无。
 */
static void line_follow_update_search(uint32_t dt_ms, uint32_t turn_step_ms) {
    if (search_remaining_ms == 0U) {
        return;
    }
    if (dt_ms >= search_remaining_ms) {
        search_remaining_ms = 0U;
        line_follow_set_command(LINE_FOLLOW_SEARCHING, 0.0f, 0.0f);
        return;
    }
    search_remaining_ms -= dt_ms;
    uint32_t elapsed_ms = LINE_FOLLOW_SEARCH_TIMEOUT_MS - search_remaining_ms;
    if (elapsed_ms < LINE_FOLLOW_SEARCH_STRAIGHT_MS) {
        return;
    }

    uint32_t sweep_ms = elapsed_ms - LINE_FOLLOW_SEARCH_STRAIGHT_MS;
    int first_direction = last_tracking_error >= LINE_FOLLOW_SEARCH_MIN_TURN_ERROR ? 1 : -1;
    /* 先向一侧，再给反方向双倍时间越过原航向，最后向第一侧收回。 */
    bool opposite_sweep = sweep_ms >= LINE_FOLLOW_SEARCH_TURN_MS &&
                          sweep_ms < 3U * LINE_FOLLOW_SEARCH_TURN_MS;
    int direction = opposite_sweep ? -first_direction : first_direction;
    if (follow_status.line_mask == candidate_line_mask &&
        line_follow_isolated_outer(candidate_line_mask) &&
        stable_samples >= LINE_FOLLOW_STABLE_SAMPLES &&
        strong_turn_elapsed_ms >= LINE_FOLLOW_STRONG_TURN_CONFIRM_MS) {
        /* 外侧探头保持有效时对准它，同时保留找线状态和总时限。 */
        direction = strong_turn_direction;
    }

    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
    float limit_rad_s = fminf(LINE_FOLLOW_SEARCH_TURN_RAD_S, line_follow_turn_limit(speed_mm_s));
    float turn_rad_s =
        line_follow_ramp_turn((float)direction * limit_rad_s, limit_rad_s, turn_step_ms);
    line_follow_set_command(LINE_FOLLOW_SEARCHING, speed_mm_s, turn_rad_s);
}

/** line_follow_note_missing_line：累计全白或不可信样本，达到门槛后找线。参数及返回：无。 */
static void line_follow_note_missing_line(void) {
    stable_samples = 0U;
    (void)line_follow_strong_turn_pending(0, 0U);
    if ((follow_status.state == LINE_FOLLOW_TRACKING &&
         ++invalid_samples >= LINE_FOLLOW_LOST_CONFIRM_SAMPLES) ||
        follow_status.state == LINE_FOLLOW_ACQUIRING) {
        line_follow_start_search();
    }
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
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    float dt_s = (float)dt_ms / 1000.0f;
    steering_elapsed_s += dt_s;
#endif

    bool has_line = follow_status.active_sensor_count != 0U;
    bool wide_line = line_segment_count == 1U &&
                     follow_status.active_sensor_count > LINE_FOLLOW_MAX_ACTIVE_SENSORS;
    /* 调度延迟期间没有观测到探头，单次最多按一个正常采样周期计入。 */
    uint32_t turn_step_ms = dt_ms < CHASSIS_CONTROL_PERIOD_MS ? dt_ms : CHASSIS_CONTROL_PERIOD_MS;
    line_follow_update_search(dt_ms, turn_step_ms);
    bool tracking = follow_status.state == LINE_FOLLOW_TRACKING;
    if (!has_line) {
        line_follow_note_missing_line();
        return;
    }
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

    /* 从中心或另一侧直接跳到最外侧时，需要先看到同侧内一格的线型。 */
    bool isolated_outer = line_follow_isolated_outer(control_line_mask) &&
                          (!tracking || follow_status.position_error * last_tracking_error <= 0.0f);
    if (isolated_outer && search_remaining_ms == 0U) {
        line_follow_note_missing_line();
        return;
    }
    invalid_samples = 0U;
    if (control_line_mask != candidate_line_mask) {
        candidate_line_mask = control_line_mask;
        stable_samples = 1U;
    } else if (stable_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        ++stable_samples;
    }

    int turn_direction = 0;
    if (isolated_outer ||
        (!wide_line && fabsf(follow_status.position_error) >= LINE_FOLLOW_STRONG_TURN_ERROR)) {
        turn_direction = follow_status.position_error > 0.0f ? 1 : -1;
    }
    if (line_follow_strong_turn_pending(turn_direction, turn_step_ms)) {
        if (tracking) {
            float speed_mm_s = fminf(LINE_FOLLOW_PENDING_SPEED_MM_S, forward_speed_mm_s);
            /* 待确认时内轮目标至少为车体速度的一半，低速下也不会反转。 */
            float turn_limit_rad_s = fminf(LINE_FOLLOW_PENDING_TURN_RAD_S,
                                          speed_mm_s / CHASSIS_TRACK_WIDTH_MM);
            turn_limit_rad_s = fminf(turn_limit_rad_s, LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
            float requested_rad_s = 0.0f;
            if (stable_samples >= LINE_FOLLOW_STABLE_SAMPLES) {
                requested_rad_s = copysignf(turn_limit_rad_s, follow_status.position_error);
            }
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
            pid_reset(&steering_pid_state);
            steering_elapsed_s = 0.0f;
#endif
            line_follow_set_command(LINE_FOLLOW_TRACKING, speed_mm_s,
                                    line_follow_ramp_turn(requested_rad_s, turn_limit_rad_s,
                                                          turn_step_ms));
        }
        return;
    }
    if (isolated_outer || stable_samples < LINE_FOLLOW_STABLE_SAMPLES) {
        /* 保持当前行驶目标，直至新线型确认。 */
        return;
    }

    if (wide_line) {
        search_remaining_ms = 0U;
        float speed_mm_s = fminf(LINE_FOLLOW_WIDE_SPEED_MM_S, forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
        pid_reset(&steering_pid_state);
        steering_elapsed_s = 0.0f;
#endif
        line_follow_set_command(LINE_FOLLOW_TRACKING, speed_mm_s, 0.0f);
        return;
    }

    float angular_speed_rad_s;
    float turn_limit_rad_s = line_follow_turn_limit(forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    /* 首次捕获从当前采样周期起积分；循迹中计入等待线型确认的周期。 */
    float control_dt_s = follow_status.state == LINE_FOLLOW_TRACKING ? steering_elapsed_s : dt_s;
    steering_elapsed_s = 0.0f;
    if (!pid_step(&steering_pid_state, &steering_pid_gains, follow_status.position_error,
                  control_dt_s, 0.0f, -turn_limit_rad_s, turn_limit_rad_s, &angular_speed_rad_s)) {
        /* PID 计算失败时保持上一条有效行驶目标。 */
        return;
    }
#else
    angular_speed_rad_s = follow_status.position_error * LINE_FOLLOW_STEERING_KP_RAD_S;
#endif
    angular_speed_rad_s = line_follow_ramp_turn(angular_speed_rad_s, turn_limit_rad_s, turn_step_ms);
    last_tracking_error = follow_status.position_error;
    search_remaining_ms = 0U;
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
