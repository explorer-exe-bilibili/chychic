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
_Static_assert(LINE_FOLLOW_LOST_CONFIRM_MS > 0U, "Line lost confirmation must be positive");
_Static_assert(LINE_FOLLOW_SEARCH_TURN_MS > 0U, "Line search turn duration must be positive");
_Static_assert(LINE_FOLLOW_SEARCH_TIMEOUT_MS == 0U ||
                   LINE_FOLLOW_SEARCH_TIMEOUT_MS >
                       LINE_FOLLOW_SEARCH_STRAIGHT_MS + LINE_FOLLOW_SEARCH_TURN_MS,
               "Non-zero line search timeout must allow scanning both sides");
_Static_assert(LINE_FOLLOW_STRONG_TURN_CONFIRM_MS > 0U,
               "Strong turn confirmation must be positive");
_Static_assert(LINE_FOLLOW_MAX_ACTIVE_SENSORS > 0U &&
                   LINE_FOLLOW_MAX_ACTIVE_SENSORS <= LINE_SENSOR_COUNT,
               "LINE_FOLLOW_MAX_ACTIVE_SENSORS must be in [1, 5]");

/* follow_status：模块私有状态；enabled 默认 false，上电不自动运动。 */
static line_follow_status_t follow_status;
/* oversample_active_counts / oversample_total_count：当前控制周期内的过采样窗口统计。 */
static uint8_t oversample_active_counts[LINE_SENSOR_COUNT];
static uint8_t oversample_total_count;
/* latest_raw_levels / latest_raw_line_mask：最近一次高频采样得到的原始电平及归一化位图。 */
static uint8_t latest_raw_levels;
static uint8_t latest_raw_line_mask;
/* channel_confidence / filtered_line_mask：各路独立低通置信度 [0, 1] 与施密特迟滞位图。 */
static float channel_confidence[LINE_SENSOR_COUNT];
static uint8_t filtered_line_mask;
/* has_filtered_error / filtered_position_error：平滑后的连续位置偏差。 */
static bool has_filtered_error;
static float filtered_position_error;
static uint32_t missing_line_ms; /* 丢线漏桶累计时间，毫秒。 */
static float last_tracking_error; /* 上次生成有效转向目标时确认的位置偏差。 */
static int strong_turn_direction; /* 正数为左、负数为右、零为无大偏差。 */
static uint32_t strong_turn_elapsed_ms; /* 同侧大偏差漏桶累计确认时间，毫秒。 */
static bool was_strong_turn_pending; /* 上一周期是否处于大转向待确认态，避免反复复位 PID。 */
static bool search_active;           /* 是否正在主动低速寻线。 */
static uint32_t search_elapsed_ms;   /* 本次寻线已推进的时间（无超时模式下自动周期回绕），毫秒。 */
static uint32_t search_straight_ms;  /* 本次寻线开头的直行时长，偏侧丢线时为 0。 */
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
 * line_follow_update_channel_filter：结算过采样窗口并更新五路独立置信度与施密特位图。
 * step_ms：本次可计入滤波器的采样时间，毫秒。返回：无。
 */
static void line_follow_update_channel_filter(uint32_t step_ms) {
    if (oversample_total_count == 0U) {
        /* 上层未做高频过采样时，回退为当前周期即时读一次 GPIO。 */
        app_line_follow_sample();
    }
    uint8_t sample_count = oversample_total_count;
    float alpha = LINE_FOLLOW_CHANNEL_FILTER_TAU_MS <= 0.0f
                      ? 1.0f
                      : (float)step_ms / (LINE_FOLLOW_CHANNEL_FILTER_TAU_MS + (float)step_ms);

    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        float window_ratio = (float)oversample_active_counts[sensor_index] / (float)sample_count;
        oversample_active_counts[sensor_index] = 0U;

        float confidence =
            channel_confidence[sensor_index] + alpha * (window_ratio - channel_confidence[sensor_index]);
        confidence = fmaxf(0.0f, fminf(1.0f, confidence));
        channel_confidence[sensor_index] = confidence;
        follow_status.channel_confidence_pct[sensor_index] = (uint8_t)lroundf(confidence * 100.0f);

        uint8_t channel_bit = (uint8_t)(1U << sensor_index);
        if ((filtered_line_mask & channel_bit) != 0U) {
            if (confidence <= LINE_FOLLOW_CHANNEL_OFF_THRESHOLD) {
                filtered_line_mask &= (uint8_t)~channel_bit;
            }
        } else if (confidence >= LINE_FOLLOW_CHANNEL_ON_THRESHOLD) {
            filtered_line_mask |= channel_bit;
        }
    }

    oversample_total_count = 0U;
    follow_status.raw_levels = latest_raw_levels;
    follow_status.raw_line_mask = latest_raw_line_mask;
    follow_status.line_mask = filtered_line_mask;
    follow_status.oversample_count = sample_count;
}

/**
 * line_follow_segment_centroid：按选中线段内各通道置信度计算软加权质心。
 * segment_mask：连续线段对应的探头位图。返回：位置偏差，范围 [-2, 2]。
 */
static float line_follow_segment_centroid(uint8_t segment_mask) {
    float weighted_sum = 0.0f;
    float confidence_sum = 0.0f;
    float fallback_sum = 0.0f;
    uint8_t bit_count = 0U;

    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        if ((segment_mask & (1U << sensor_index)) == 0U) {
            continue;
        }
        float confidence = channel_confidence[sensor_index];
        weighted_sum += sensor_weights[sensor_index] * confidence;
        confidence_sum += confidence;
        fallback_sum += sensor_weights[sensor_index];
        ++bit_count;
    }

    if (confidence_sum > 1e-6f) {
        return weighted_sum / confidence_sum;
    }
    return bit_count > 0U ? fallback_sum / (float)bit_count : 0.0f;
}

/**
 * line_follow_select_segments：按参考位置挑选最近的线段，并计算其软加权质心。
 * line_mask 是滤波后探头位图，reference_error 是参考偏差，初次捕获时为 0。
 * position_error 接收选中线段的中心偏差；遇到并列时沿用参考偏差。
 * 返回参与此次控制的探头位图，并列的线段合在同一位图中。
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
        uint8_t segment_mask = 0U;
        do {
            segment_mask |= (uint8_t)(1U << sensor_index);
            ++sensor_index;
        } while (sensor_index < LINE_SENSOR_COUNT && (line_mask & (1U << sensor_index)) != 0U);

        float segment_error = line_follow_segment_centroid(segment_mask);
        float distance = fabsf(segment_error - reference_error);
        if (distance + 1e-5f < nearest_distance) {
            nearest_distance = distance;
            selected_mask = segment_mask;
            *position_error = segment_error;
        } else if (fabsf(distance - nearest_distance) <= 1e-5f) {
            selected_mask |= segment_mask;
            *position_error = reference_error;
        }
    }
    return selected_mask;
}

/**
 * line_follow_smooth_error：对位置偏差执行单拍跳变限幅与一阶低通平滑。
 * raw_error：本拍软加权质心偏差；step_ms：本拍可计入的采样时间，毫秒。
 * 返回：平滑后的连续位置偏差，范围 [-2, 2]。
 */
static float line_follow_smooth_error(float raw_error, uint32_t step_ms) {
    if (!has_filtered_error) {
        filtered_position_error = fmaxf(-2.0f, fminf(2.0f, raw_error));
        has_filtered_error = true;
        return filtered_position_error;
    }

    float delta = raw_error - filtered_position_error;
    if (LINE_FOLLOW_MAX_ERROR_STEP > 0.0f) {
        float max_step =
            LINE_FOLLOW_MAX_ERROR_STEP * (float)step_ms / (float)CHASSIS_CONTROL_PERIOD_MS;
        delta = fmaxf(-max_step, fminf(max_step, delta));
    }

    float alpha = LINE_FOLLOW_ERROR_FILTER_TAU_MS <= 0.0f
                      ? 1.0f
                      : (float)step_ms / (LINE_FOLLOW_ERROR_FILTER_TAU_MS + (float)step_ms);
    filtered_position_error = fmaxf(-2.0f, fminf(2.0f, filtered_position_error + alpha * delta));
    return filtered_position_error;
}

/**
 * line_follow_strong_turn_pending：以漏桶方式更新同侧大偏差确认时间。
 * direction 为大偏差方向，0 表示短暂回中或缺失时按 step_ms 衰减；反侧直接切换。
 * step_ms 为本次可计入的采样时间，毫秒。
 * 返回：存在大偏差且累计确认尚未达到门槛时为 true。
 */
static bool line_follow_strong_turn_pending(int direction, uint32_t step_ms) {
    if (direction == 0) {
        strong_turn_elapsed_ms =
            strong_turn_elapsed_ms > step_ms ? strong_turn_elapsed_ms - step_ms : 0U;
        if (strong_turn_elapsed_ms == 0U) {
            strong_turn_direction = 0;
        }
        return false;
    }

    if (direction != strong_turn_direction) {
        strong_turn_direction = direction;
        strong_turn_elapsed_ms = 0U;
    } else {
        uint32_t remaining_ms = LINE_FOLLOW_STRONG_TURN_CONFIRM_MS - strong_turn_elapsed_ms;
        strong_turn_elapsed_ms += step_ms < remaining_ms ? step_ms : remaining_ms;
    }
    return strong_turn_elapsed_ms < LINE_FOLLOW_STRONG_TURN_CONFIRM_MS;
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

/** line_follow_isolated_outer：mask 为滤波线型；仅有一只最外侧探头有效时返回 true。 */
static bool line_follow_isolated_outer(uint8_t mask) {
    return mask == 0x01U || mask == (1U << (LINE_SENSOR_COUNT - 1U));
}

/** line_follow_reset_tracking：清除过采样窗口、通道滤波、找线和转向历史。参数及返回：无。 */
static void line_follow_reset_tracking(void) {
    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        oversample_active_counts[sensor_index] = 0U;
        channel_confidence[sensor_index] = 0.0f;
        follow_status.channel_confidence_pct[sensor_index] = 0U;
    }
    oversample_total_count = 0U;
    filtered_line_mask = 0U;
    has_filtered_error = false;
    filtered_position_error = 0.0f;
    missing_line_ms = 0U;
    last_tracking_error = 0.0f;
    strong_turn_direction = 0;
    strong_turn_elapsed_ms = 0U;
    was_strong_turn_pending = false;
    search_active = false;
    search_elapsed_ms = 0U;
    search_straight_ms = 0U;
    follow_status.oversample_count = 0U;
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

/** line_follow_start_search：低速进入寻线状态；居中丢线先直行，偏侧丢线立刻向偏出侧扫。 */
static void line_follow_start_search(void) {
    missing_line_ms = 0U;
    has_filtered_error = false;
    was_strong_turn_pending = false;
    search_active = true;
    search_elapsed_ms = 0U;
    search_straight_ms = fabsf(last_tracking_error) >= LINE_FOLLOW_SEARCH_MIN_TURN_ERROR
                             ? 0U
                             : LINE_FOLLOW_SEARCH_STRAIGHT_MS;
    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    pid_reset(&steering_pid_state);
    steering_elapsed_s = 0.0f;
#endif
    line_follow_set_command(LINE_FOLLOW_SEARCHING, speed_mm_s, 0.0f);
}

/**
 * line_follow_update_search：推进低速左右循环扫线；仅在配置了正超时时才超时停车。
 * dt_ms 为找线计时增量，turn_step_ms 为本次角速度斜坡可计入的时间。返回：无。
 */
static void line_follow_update_search(uint32_t dt_ms, uint32_t turn_step_ms) {
    if (!search_active) {
        return;
    }

    const uint32_t sweep_cycle_ms = 4U * LINE_FOLLOW_SEARCH_TURN_MS;
    if (LINE_FOLLOW_SEARCH_TIMEOUT_MS > 0U) {
        if (dt_ms >= LINE_FOLLOW_SEARCH_TIMEOUT_MS - search_elapsed_ms) {
            search_active = false;
            search_elapsed_ms = LINE_FOLLOW_SEARCH_TIMEOUT_MS;
            line_follow_set_command(LINE_FOLLOW_SEARCHING, 0.0f, 0.0f);
            return;
        }
        search_elapsed_ms += dt_ms;
    } else if (search_elapsed_ms < search_straight_ms) {
        uint32_t straight_left = search_straight_ms - search_elapsed_ms;
        if (dt_ms < straight_left) {
            search_elapsed_ms += dt_ms;
            return;
        }
        uint32_t overflow_ms = dt_ms - straight_left;
        search_elapsed_ms = search_straight_ms + (overflow_ms % sweep_cycle_ms);
    } else {
        uint32_t wrapped_sweep_ms = (search_elapsed_ms - search_straight_ms + dt_ms) % sweep_cycle_ms;
        search_elapsed_ms = search_straight_ms + wrapped_sweep_ms;
    }

    if (search_elapsed_ms < search_straight_ms) {
        return;
    }

    uint32_t sweep_ms = (search_elapsed_ms - search_straight_ms) % sweep_cycle_ms;
    /* 对称按上次确认偏差的符号决定首段扫线方向；居中无明显偏向时默认先向右扫。 */
    int first_direction = -1;
    if (last_tracking_error >= LINE_FOLLOW_SEARCH_MIN_TURN_ERROR) {
        first_direction = 1;
    } else if (last_tracking_error <= -LINE_FOLLOW_SEARCH_MIN_TURN_ERROR) {
        first_direction = -1;
    }

    /* 以 4T 为周期对称左右循环扫线：[0,T) 与 [3T,4T) 向首侧，[T,3T) 向反侧，不停车。 */
    bool opposite_sweep = sweep_ms >= LINE_FOLLOW_SEARCH_TURN_MS &&
                          sweep_ms < 3U * LINE_FOLLOW_SEARCH_TURN_MS;
    int direction = opposite_sweep ? -first_direction : first_direction;
    if (line_follow_isolated_outer(follow_status.line_mask) &&
        strong_turn_direction != 0 &&
        strong_turn_elapsed_ms >= LINE_FOLLOW_STRONG_TURN_CONFIRM_MS) {
        /* 外侧探头保持有效时持续对准它，引导把黑线拉回视野。 */
        direction = strong_turn_direction;
    }

    float speed_mm_s = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, forward_speed_mm_s);
    float limit_rad_s = fminf(LINE_FOLLOW_SEARCH_TURN_RAD_S, line_follow_turn_limit(speed_mm_s));
    float turn_rad_s =
        line_follow_ramp_turn((float)direction * limit_rad_s, limit_rad_s, turn_step_ms);
    line_follow_set_command(LINE_FOLLOW_SEARCHING, speed_mm_s, turn_rad_s);
}

/**
 * line_follow_note_missing_line：以漏桶方式累计丢线时间，同时衰减大转向确认。
 * step_ms：本次可计入的时间增量，毫秒。返回：无。
 */
static void line_follow_note_missing_line(uint32_t step_ms) {
    (void)line_follow_strong_turn_pending(0, step_ms);
    was_strong_turn_pending = false;
    if (follow_status.state == LINE_FOLLOW_TRACKING ||
        follow_status.state == LINE_FOLLOW_ACQUIRING) {
        uint32_t remaining_ms = LINE_FOLLOW_LOST_CONFIRM_MS - missing_line_ms;
        missing_line_ms += step_ms < remaining_ms ? step_ms : remaining_ms;
        if (missing_line_ms >= LINE_FOLLOW_LOST_CONFIRM_MS) {
            line_follow_start_search();
        }
    }
}

void app_line_follow_init(void) {
    follow_status = (line_follow_status_t){0};
    latest_raw_levels = 0U;
    latest_raw_line_mask = 0U;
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

void app_line_follow_sample(void) {
    uint8_t raw_levels = bsp_line_sensor_read_raw();
    uint8_t normalized_mask = line_follow_normalize(raw_levels);
    latest_raw_levels = raw_levels;
    latest_raw_line_mask = normalized_mask;

    if (oversample_total_count < UINT8_MAX) {
        ++oversample_total_count;
        for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
            if ((normalized_mask & (1U << sensor_index)) != 0U) {
                ++oversample_active_counts[sensor_index];
            }
        }
    }
}

void app_line_follow_update(uint32_t dt_ms) {
    if (dt_ms == 0U) {
        return;
    }

    /* 调度延迟期间没有观测到探头，单次最多按一个正常采样周期计入。 */
    uint32_t step_ms = dt_ms < CHASSIS_CONTROL_PERIOD_MS ? dt_ms : CHASSIS_CONTROL_PERIOD_MS;
    line_follow_update_channel_filter(step_ms);

    follow_status.active_sensor_count = 0U;
    uint8_t line_segment_count = 0U;     /* 相邻黑线探头算一段，分开的黑线算多段。 */
    bool previous_sensor_active = false; /* 前一只探头在滤波后是否识别到黑线。 */
    for (uint8_t sensor_index = 0U; sensor_index < LINE_SENSOR_COUNT; ++sensor_index) {
        bool sensor_active = (follow_status.line_mask & (1U << sensor_index)) != 0U;
        if (sensor_active) {
            ++follow_status.active_sensor_count;
            if (!previous_sensor_active) {
                ++line_segment_count;
            }
        }
        previous_sensor_active = sensor_active;
    }

    /* 禁用时仍采样并更新滤波快照供调试，但不抢占手动 chassis_set_velocity 设置的目标。 */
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
    bool tracking = follow_status.state == LINE_FOLLOW_TRACKING;
    if (!has_line) {
        line_follow_update_search(dt_ms, step_ms);
        line_follow_note_missing_line(step_ms);
        return;
    }

    float reference_error = has_filtered_error ? filtered_position_error : last_tracking_error;
    float raw_error = reference_error;
    uint8_t control_line_mask = follow_status.line_mask;
    if (wide_line) {
        /* 四路宽线与五路宽线按同类处理；保留最后能确认方向的偏差。 */
        control_line_mask = LINE_SENSOR_MASK;
        raw_error = last_tracking_error;
    } else if (line_segment_count > 1U) {
        control_line_mask =
            line_follow_select_segments(follow_status.line_mask, reference_error, &raw_error);
    } else {
        raw_error = line_follow_segment_centroid(follow_status.line_mask);
    }

    /* 从中心或另一侧直接跳到最外侧时，需要先看到同侧内一格的线型。 */
    bool isolated_outer = line_follow_isolated_outer(control_line_mask) &&
                          (!tracking || raw_error * last_tracking_error <= 0.0f);
    if (isolated_outer && !search_active) {
        follow_status.position_error = raw_error;
        line_follow_note_missing_line(step_ms);
        return;
    }

    /* 有效线型通过通道滤波后，按漏桶方式快速回退丢线累计时间。 */
    uint32_t decay_ms = 2U * step_ms;
    missing_line_ms = missing_line_ms > decay_ms ? missing_line_ms - decay_ms : 0U;

    int turn_direction = 0;
    if (isolated_outer || (!wide_line && fabsf(raw_error) >= LINE_FOLLOW_STRONG_TURN_ERROR)) {
        turn_direction = raw_error > 0.0f ? 1 : -1;
    }
    if (line_follow_strong_turn_pending(turn_direction, step_ms)) {
        follow_status.position_error = raw_error;
        if (tracking) {
            float speed_mm_s = fminf(LINE_FOLLOW_PENDING_SPEED_MM_S, forward_speed_mm_s);
            /* 待确认时内轮目标至少为车体速度的一半，低速下也不会反转。 */
            float turn_limit_rad_s = fminf(LINE_FOLLOW_PENDING_TURN_RAD_S,
                                           speed_mm_s / CHASSIS_TRACK_WIDTH_MM);
            turn_limit_rad_s = fminf(turn_limit_rad_s, LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
            float requested_rad_s = copysignf(turn_limit_rad_s, raw_error);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
            if (!was_strong_turn_pending) {
                pid_reset(&steering_pid_state);
                was_strong_turn_pending = true;
            }
            steering_elapsed_s = 0.0f;
#else
            was_strong_turn_pending = true;
#endif
            line_follow_set_command(LINE_FOLLOW_TRACKING, speed_mm_s,
                                    line_follow_ramp_turn(requested_rad_s, turn_limit_rad_s,
                                                          step_ms));
        } else {
            line_follow_update_search(dt_ms, step_ms);
        }
        return;
    }
    was_strong_turn_pending = false;
    if (isolated_outer) {
        follow_status.position_error = raw_error;
        line_follow_update_search(dt_ms, step_ms);
        return;
    }

    missing_line_ms = 0U;
    if (wide_line) {
        search_active = false;
        search_elapsed_ms = 0U;
        follow_status.position_error = last_tracking_error;
        float speed_mm_s = fminf(LINE_FOLLOW_WIDE_SPEED_MM_S, forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
        pid_reset(&steering_pid_state);
        steering_elapsed_s = 0.0f;
#endif
        line_follow_set_command(LINE_FOLLOW_TRACKING, speed_mm_s, 0.0f);
        return;
    }

    float smoothed_error = line_follow_smooth_error(raw_error, step_ms);
    follow_status.position_error = smoothed_error;

    float angular_speed_rad_s;
    float turn_limit_rad_s = line_follow_turn_limit(forward_speed_mm_s);
#ifdef LINE_FOLLOW_STEERING_PID_GAINS
    /* 首次捕获从当前采样周期起积分；循迹中计入保持上一目标的周期。 */
    float control_dt_s = follow_status.state == LINE_FOLLOW_TRACKING ? steering_elapsed_s : dt_s;
    if (control_dt_s <= 0.0f) {
        control_dt_s = dt_s;
    }
    steering_elapsed_s = 0.0f;
    if (!pid_step(&steering_pid_state, &steering_pid_gains, smoothed_error, control_dt_s, 0.0f,
                  -turn_limit_rad_s, turn_limit_rad_s, &angular_speed_rad_s)) {
        /* PID 计算失败时保持上一条有效行驶目标。 */
        return;
    }
#else
    angular_speed_rad_s = smoothed_error * LINE_FOLLOW_STEERING_KP_RAD_S;
#endif
    angular_speed_rad_s = line_follow_ramp_turn(angular_speed_rad_s, turn_limit_rad_s, step_ms);
    last_tracking_error = smoothed_error;
    search_active = false;
    search_elapsed_ms = 0U;
    /* 测速、斜坡和 PWM 仍由主循环的 chassis_update 完成。 */
    line_follow_set_command(LINE_FOLLOW_TRACKING, forward_speed_mm_s, angular_speed_rad_s);
}

bool app_line_follow_get_status(line_follow_status_t *status) {
    if (status == NULL) {
        return false;
    }
    *status = follow_status;
    return true; /* 复制状态副本，避免外部直接修改。 */
}
