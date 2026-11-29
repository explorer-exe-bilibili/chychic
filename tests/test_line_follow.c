#include "app_line_follow.h"
#include "bsp_line_sensor.h"
#include "chassis.h"
#include "chassis_config.h"
#include "line_follow_config.h"
#include "main.h"
#include "motor_speed.h"
#include "tim.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>

/* timer_registers / test_gpio_b：电机定时器和五路输入的测试寄存器。 */
static TIM_TypeDef timer_registers[3];
TIM_HandleTypeDef htim2 = {&timer_registers[0]};
TIM_HandleTypeDef htim3 = {&timer_registers[1]};
TIM_HandleTypeDef htim4 = {&timer_registers[2]};
GPIO_TypeDef test_gpio_b;
static const uint16_t output_pins[LINE_SENSOR_COUNT] = {LINE_OUT1_Pin, LINE_OUT2_Pin, LINE_OUT3_Pin,
                                                        LINE_OUT4_Pin, LINE_OUT5_Pin};

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel) {
    (void)timer;
    (void)channel;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel) {
    (void)timer;
    (void)channel;
    return HAL_OK;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *gpio_port, uint16_t gpio_pin) {
    return (gpio_port->IDR & gpio_pin) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

/** assert_close：比较浮点结果。actual/expected：实测和期望值。返回：无。 */
static void assert_close(float actual, float expected) {
    assert(fabsf(actual - expected) < 0.001f);
}

/** get_status：取得循迹缓存副本。参数：无。返回：当前状态。 */
static line_follow_status_t get_status(void) {
    line_follow_status_t status;
    assert(app_line_follow_get_status(&status));
    return status;
}

/**
 * set_line_mask：设置物理左到右的模拟黑线分布。
 * line_mask：bit0 最左、bit4 最右，1 为黑线。返回：无。
 * 按编译配置生成模块原始电平，测试同时覆盖低有效和高有效、正序和反序安装。
 */
static void set_line_mask(uint8_t line_mask) {
    test_gpio_b.IDR = 0U;
    for (uint8_t output_index = 0U; output_index < LINE_SENSOR_COUNT; ++output_index) {
        uint8_t physical_index =
            LINE_FOLLOW_REVERSE_SENSOR_ORDER ? LINE_SENSOR_COUNT - 1U - output_index : output_index;
        bool on_line = (line_mask & (1U << physical_index)) != 0U;
        bool high_level = LINE_FOLLOW_ACTIVE_LOW ? !on_line : on_line;
        if (high_level) {
            test_gpio_b.IDR |= output_pins[output_index];
        }
    }
}

/** reset_fixture：初始化实际底盘和循迹模块，默认模拟中间一只探头压线。返回：无。 */
static void reset_fixture(void) {
    for (unsigned int index = 0U; index < 3U; ++index) {
        timer_registers[index] = (TIM_TypeDef){0};
    }
    htim2.Instance->ARR = 65535U;
    htim3.Instance->ARR = 65535U;
    htim4.Instance->ARR = 99U;
    assert(chassis_init());
    app_line_follow_init();
    set_line_mask(0x04U);
}

/** control_tick：按实际主循环顺序执行一次。dt_ms：更新间隔，毫秒。返回：无。 */
static void control_tick(uint32_t dt_ms) {
    app_line_follow_update(dt_ms);
    chassis_update(dt_ms);
}

/** confirm_line：连续采样到有效线型稳定。参数：无。返回：无。 */
static void confirm_line(void) {
    for (unsigned int sample_index = 0U; sample_index < LINE_FOLLOW_STABLE_SAMPLES;
         ++sample_index) {
        control_tick(10U);
    }
}

/** wheel_pwm：返回指定 wheel_id 所用两路 PWM 比较值之和。 */
static uint32_t wheel_pwm(motor_id_t wheel_id) {
    unsigned int channel = 2U * (unsigned int)wheel_id;
    return htim4.Instance->compare[channel] + htim4.Instance->compare[channel + 1U];
}

/** assert_stopped：检查四路比较值均为零。参数：无。返回：无。 */
static void assert_stopped(void) {
    for (unsigned int channel = 0U; channel < 4U; ++channel) {
        assert(htim4.Instance->compare[channel] == 0U);
    }
}

/** test_gpio_mapping：逐个验证 PB12～PB15、PB3 对应原始 bit0～bit4。返回：无。 */
static void test_gpio_mapping(void) {
    for (uint8_t output_index = 0U; output_index < LINE_SENSOR_COUNT; ++output_index) {
        test_gpio_b.IDR = output_pins[output_index] | (1U << 6);
        assert(bsp_line_sensor_read_raw() == (uint8_t)(1U << output_index));
    }
    test_gpio_b.IDR = 0U;
    assert(bsp_line_sensor_read_raw() == 0U);
}

/** test_start_stop_and_manual_mode：验证默认停住、明确启动、退出后手动控制。返回：无。 */
static void test_start_stop_and_manual_mode(void) {
    reset_fixture();
    confirm_line();
    assert(!get_status().enabled);
    assert(get_status().state == LINE_FOLLOW_DISABLED);
    assert(get_status().line_mask == 0x04U);
    assert_stopped();
    assert(!app_line_follow_get_status(NULL));

    chassis_set_velocity(200.0f, 0.0f);
    control_tick(100U); /* 禁用时采样不能抢占外部手动指令。 */
    assert(wheel_pwm(MOTOR_LEFT) > 0U);
    app_line_follow_start();
    assert(wheel_pwm(MOTOR_LEFT) > 0U);
    assert(get_status().state == LINE_FOLLOW_ACQUIRING);
    assert_close(get_status().linear_speed_mm_s,
                 fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S));

    for (unsigned int sample_index = 1U; sample_index < LINE_FOLLOW_STABLE_SAMPLES;
         ++sample_index) {
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_ACQUIRING);
        assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);
    }
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    assert_close(get_status().angular_speed_rad_s, 0.0f);
    assert(wheel_pwm(MOTOR_LEFT) == wheel_pwm(MOTOR_RIGHT));
    assert(wheel_pwm(MOTOR_LEFT) > 0U);

    app_line_follow_stop();
    assert(!get_status().enabled);
    assert_stopped();
    confirm_line();
    assert_stopped();
    chassis_set_velocity(200.0f, 0.0f);
    control_tick(100U);
    assert(wheel_pwm(MOTOR_LEFT) > 0U);
}

/** assert_wide_pattern_passes：验证行驶中读到 line_mask 宽线后仍有输出。返回：无。 */
static void assert_wide_pattern_passes(uint8_t line_mask) {
    app_line_follow_start();
    set_line_mask(0x04U);
    confirm_line();
    control_tick(100U);
    assert(get_status().state == LINE_FOLLOW_TRACKING);

    set_line_mask(line_mask);
    for (unsigned int sample = 1U; sample < LINE_FOLLOW_STABLE_SAMPLES; ++sample) {
        control_tick(10U);
        assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    }

    const float wide_speed = fminf(LINE_FOLLOW_WIDE_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    for (unsigned int sample = 0U; sample < 60U; ++sample) {
        control_tick(10U);
        line_follow_status_t status = get_status();
        assert(status.state == LINE_FOLLOW_TRACKING);
        assert(status.line_mask == line_mask);
        assert_close(status.linear_speed_mm_s, wide_speed);
        assert_close(status.angular_speed_rad_s, 0.0f);
        assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);
    }

    set_line_mask(0x08U);
    confirm_line();
    assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    assert(get_status().angular_speed_rad_s < 0.0f);
}

/** test_all_patterns：枚举五路全部 32 种分布，核对位置和行驶方式。返回：无。 */
static void test_all_patterns(void) {
    static const struct {
        uint8_t mask;
        uint8_t width;
        float error;
    } contiguous_patterns[] = {
        {1, 1, 2.0f}, {2, 1, 1.0f}, {4, 1, 0.0f}, {8, 1, -1.0f}, {16, 1, -2.0f},
        {3, 2, 1.5f}, {6, 2, 0.5f}, {12, 2, -0.5f}, {24, 2, -1.5f},
        {7, 3, 1.0f}, {14, 3, 0.0f}, {28, 3, -1.0f},
        {15, 4, 0.5f}, {30, 4, -0.5f}, {31, 5, 0.0f},
    };
    static const uint8_t ambiguous_masks[] = {5,  9,  10, 11, 13, 17, 18, 19,
                                              20, 21, 22, 23, 25, 26, 27, 29};

    bool covered[32] = {false};
    reset_fixture();
    for (size_t i = 0; i < sizeof(contiguous_patterns) / sizeof(contiguous_patterns[0]); ++i) {
        uint8_t mask = contiguous_patterns[i].mask;
        covered[mask] = true;
        if (contiguous_patterns[i].width > LINE_FOLLOW_MAX_ACTIVE_SENSORS) {
            assert_wide_pattern_passes(mask);
            continue;
        }

        app_line_follow_start();
        set_line_mask(mask);
        confirm_line();
        control_tick(100U);
        line_follow_status_t status = get_status();
        assert(status.state == LINE_FOLLOW_TRACKING);
        assert(status.line_mask == mask);
        assert_close(status.position_error, contiguous_patterns[i].error);
        assert(fabsf(status.angular_speed_rad_s) <= LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);

        float left_target;
        float right_target;
        chassis_get_wheel_targets(&left_target, &right_target);
        if (status.position_error > 0.0f) {
            assert(status.angular_speed_rad_s > 0.0f);
            assert(right_target > left_target);
        } else if (status.position_error < 0.0f) {
            assert(status.angular_speed_rad_s < 0.0f);
            assert(left_target > right_target);
        } else {
            assert_close(status.angular_speed_rad_s, 0.0f);
            assert_close(left_target, right_target);
        }
    }

    for (size_t i = 0; i < sizeof(ambiguous_masks); ++i) {
        uint8_t mask = ambiguous_masks[i];
        covered[mask] = true;
        app_line_follow_start();
        set_line_mask(mask);
        confirm_line();
        for (unsigned int sample = 0U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
            control_tick(10U);
            line_follow_status_t status = get_status();
            assert(status.state == LINE_FOLLOW_TRACKING);
            assert(status.line_mask == mask);
            assert_close(status.linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
        }
    }
    covered[0] = true;
    app_line_follow_start();
    set_line_mask(0U);
    control_tick(100U);
    assert(get_status().state == LINE_FOLLOW_SEARCHING);
    assert_close(get_status().linear_speed_mm_s,
                 fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S));
    assert_close(get_status().angular_speed_rad_s, 0.0f);
    assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);
    for (unsigned int mask = 0U; mask < 32U; ++mask) {
        assert(covered[mask]);
    }
}

/** test_segment_selection：验证按已确认位置选段，以及并列时的处理。返回：无。 */
static void test_segment_selection(void) {
    reset_fixture();
    app_line_follow_start();
    set_line_mask(0x11U); /* 两端压线且无历史位置，从中间参考开始。 */
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    assert_close(get_status().position_error, 0.0f);
    assert_close(get_status().angular_speed_rad_s, 0.0f);

    set_line_mask(0x05U); /* 左外侧出现额外信号，继续使用中间探头。 */
    confirm_line();
    assert_close(get_status().angular_speed_rad_s, 0.0f);

    set_line_mask(0x08U);
    confirm_line();
    assert_close(get_status().position_error, -1.0f);

    set_line_mask(0x14U); /* 中间与最右距上次位置相同，沿用上次偏差。 */
    confirm_line();
    assert_close(get_status().position_error, -1.0f);

    set_line_mask(0x13U); /* 左侧两只和最右一只，最右离上次位置更近。 */
    confirm_line();
    line_follow_status_t status = get_status();
    assert(status.state == LINE_FOLLOW_TRACKING);
    assert(status.line_mask == 0x13U && status.active_sensor_count == 3U);
    assert_close(status.position_error, -2.0f);
    assert(status.angular_speed_rad_s < 0.0f);
}

/** test_debounce_reacquisition_and_sampling：验证抖动、重新捕获和采样唯一性。返回：无。 */
static void test_debounce_reacquisition_and_sampling(void) {
    reset_fixture();
    app_line_follow_start();
    confirm_line();
    assert_close(get_status().angular_speed_rad_s, 0.0f);
    set_line_mask(0x02U);
    control_tick(10U);
    assert_close(get_status().angular_speed_rad_s, 0.0f); /* 短暂有效线型不立刻转向。 */
    if (LINE_FOLLOW_LOST_CONFIRM_SAMPLES > 1U) {
        set_line_mask(0U);
        control_tick(10U);
        set_line_mask(0x02U);
        control_tick(10U);
        assert_close(get_status().angular_speed_rad_s, 0.0f); /* 无效样本打断线型确认。 */
    }
    set_line_mask(0x04U);
    confirm_line();
    set_line_mask(0x02U);
    confirm_line();
    float previous_turn = fminf(LINE_FOLLOW_STEERING_KP_RAD_S,
                                LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
    assert_close(get_status().angular_speed_rad_s, previous_turn);
    line_follow_status_t copy = get_status();
    copy.enabled = false;
    assert(copy.enabled != get_status().enabled); /* 修改副本不改变内部状态。 */

    /* 查询及 dt=0 不采样，也不推进连续样本计数。 */
    uint8_t previous_raw = get_status().raw_levels;
    set_line_mask(0U);
    control_tick(0U);
    assert(get_status().raw_levels == previous_raw);
    for (unsigned int sample = 1U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_TRACKING);
        assert_close(get_status().angular_speed_rad_s, previous_turn);
    }

    /* 分散读数能清除全白计数，选出的控制位图仍须连续确认。 */
    set_line_mask(0x05U);
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    if (LINE_FOLLOW_STABLE_SAMPLES > 1U) {
        assert_close(get_status().angular_speed_rad_s, previous_turn);
    }

    /* 上一串丢线已被打断，须重新累计连续全白样本。 */
    set_line_mask(0U);
    for (unsigned int sample = 1U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_TRACKING);
    }
    control_tick(0U);
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_SEARCHING);
    assert(get_status().angular_speed_rad_s > 0.0f);
    assert_close(get_status().linear_speed_mm_s,
                 fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S));
    set_line_mask(0x04U);
    for (unsigned int sample = 1U; sample < LINE_FOLLOW_STABLE_SAMPLES; ++sample) {
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_SEARCHING);
    }
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    assert_close(get_status().angular_speed_rad_s, 0.0f);

    htim3.Instance->CNT = 10U; /* 模拟左轮正向增加 10 个编码器计数。 */
    app_line_follow_update(10U);
    motor_feedback_t feedback;
    assert(motor_speed_get_feedback(MOTOR_LEFT, &feedback));
    assert(feedback.total_counts == 0); /* 循迹模块没有抢先消费编码器计数。 */
    chassis_update(10U);
    assert(motor_speed_get_feedback(MOTOR_LEFT, &feedback));
    assert(feedback.delta_counts == 10);
    assert(feedback.total_counts == 10);
}

/** test_search_continues：验证居中和偏侧丢线后持续行驶并重新捕获。参数及返回：无。 */
static void test_search_continues(void) {
    const uint8_t previous_masks[] = {0x04U, 0x08U};
    const float search_speed = fminf(LINE_FOLLOW_SEARCH_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S);
    for (size_t i = 0; i < sizeof(previous_masks) / sizeof(previous_masks[0]); ++i) {
        reset_fixture();
        app_line_follow_start();
        set_line_mask(previous_masks[i]);
        confirm_line();

        set_line_mask(0U);
        for (unsigned int sample = 0U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
            control_tick(10U);
        }
        line_follow_status_t status = get_status();
        assert(status.state == LINE_FOLLOW_SEARCHING);
        assert_close(status.linear_speed_mm_s, search_speed);
        if (i == 0U) {
            assert_close(status.angular_speed_rad_s, 0.0f);
        } else {
            assert(status.angular_speed_rad_s < 0.0f);
        }

        for (uint32_t elapsed_ms = 1U; elapsed_ms <= LINE_FOLLOW_SEARCH_TURN_MS + 300U;
             ++elapsed_ms) {
            control_tick(1U);
            status = get_status();
            assert(status.state == LINE_FOLLOW_SEARCHING);
            assert_close(status.linear_speed_mm_s, search_speed);
            if (i == 0U || elapsed_ms >= LINE_FOLLOW_SEARCH_TURN_MS) {
                assert_close(status.angular_speed_rad_s, 0.0f);
            } else {
                assert(status.angular_speed_rad_s < 0.0f);
            }
            assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);
        }

        set_line_mask(0x02U);
        confirm_line();
        assert(get_status().state == LINE_FOLLOW_TRACKING);
        assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
        assert(get_status().angular_speed_rad_s > 0.0f);
    }
}

/** test_wide_at_start_and_during_search：验证启动和找线时确认宽线可继续。参数及返回：无。 */
static void test_wide_at_start_and_during_search(void) {
    if (LINE_FOLLOW_MAX_ACTIVE_SENSORS == LINE_SENSOR_COUNT) {
        return;
    }
    reset_fixture();
    app_line_follow_start();
    set_line_mask(LINE_SENSOR_MASK);
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    assert_close(get_status().linear_speed_mm_s,
                 fminf(LINE_FOLLOW_WIDE_SPEED_MM_S, LINE_FOLLOW_FORWARD_SPEED_MM_S));
    assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);

    set_line_mask(0x02U);
    confirm_line();
    set_line_mask(0U);
    for (unsigned int sample = 0U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
        control_tick(10U);
    }
    assert(get_status().state == LINE_FOLLOW_SEARCHING);
    assert(get_status().angular_speed_rad_s > 0.0f);

    set_line_mask(LINE_FOLLOW_MAX_ACTIVE_SENSORS < 4U ? 0x0FU : LINE_SENSOR_MASK);
    control_tick(LINE_FOLLOW_SEARCH_TURN_MS);
    assert(wheel_pwm(MOTOR_LEFT) > 0U && wheel_pwm(MOTOR_RIGHT) > 0U);
    set_line_mask(LINE_SENSOR_MASK);
    for (unsigned int sample = 1U; sample < LINE_FOLLOW_STABLE_SAMPLES; ++sample) {
        control_tick(10U);
    }
    assert(get_status().state == LINE_FOLLOW_TRACKING); /* 四宽转五宽不重置确认。 */
    assert_close(get_status().angular_speed_rad_s, 0.0f);

    set_line_mask(0U);
    for (unsigned int sample = 0U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
        control_tick(10U);
    }
    assert(get_status().state == LINE_FOLLOW_SEARCHING);
    assert(get_status().angular_speed_rad_s > 0.0f); /* 宽线保留最后确认的方向。 */
}

/**
 * move_encoders：模拟左右轮转过的距离，单位为毫米，可用负值模拟后退。
 * 仅更新替身寄存器，由下一次 control_tick 按实际控制循环采样。返回：无。
 */
static void move_encoders(float left_mm, float right_mm) {
    int32_t left_counts = lroundf(left_mm / MOTOR_DISTANCE_PER_COUNT_MM);
    int32_t right_counts = lroundf(right_mm / MOTOR_DISTANCE_PER_COUNT_MM);
    htim3.Instance->CNT = (uint16_t)((int32_t)htim3.Instance->CNT + left_counts);
    htim2.Instance->CNT = (uint16_t)((int32_t)htim2.Instance->CNT - right_counts);
}

/** approach_corner：模拟居中循迹后遇到指定 edge_mask 一侧的直角弯。返回：无。 */
static void approach_corner(uint8_t edge_mask) {
    reset_fixture();
    app_line_follow_start();
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_TRACKING);

    set_line_mask(edge_mask);
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    move_encoders(10.0f, 10.0f);
    control_tick(10U);
    set_line_mask(0U);
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_CORNER_APPROACH);
    assert(get_status().linear_speed_mm_s > 0.0f);
    assert_close(get_status().angular_speed_rad_s, 0.0f);
}

/** test_corner_turn：验证左右两侧进弯距离、双轮方向和新线确认。参数及返回：无。 */
static void test_corner_turn(void) {
    const uint8_t edge_masks[] = {0x07U, 0x1CU};
    for (size_t i = 0; i < sizeof(edge_masks) / sizeof(edge_masks[0]); ++i) {
        float direction = i == 0U ? 1.0f : -1.0f;
        approach_corner(edge_masks[i]);
        move_encoders(LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM - 15.0f,
                      LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM - 15.0f);
        control_tick(10U);
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_CORNER_APPROACH);

        move_encoders(6.0f, 6.0f);
        control_tick(10U);
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_CORNER_TURNING);
        assert_close(get_status().linear_speed_mm_s, 0.0f);
        assert_close(get_status().angular_speed_rad_s,
                     direction * LINE_FOLLOW_MAX_ANGULAR_SPEED_RAD_S);
        control_tick(100U);
        float left_target;
        float right_target;
        chassis_get_wheel_targets(&left_target, &right_target);
        assert(direction * left_target < 0.0f && direction * right_target > 0.0f);

        set_line_mask(0x04U);
        confirm_line();
        assert(get_status().state == LINE_FOLLOW_CORNER_TURNING); /* 过早看到旧线。 */

        float turn_distance_mm = direction * CHASSIS_TRACK_WIDTH_MM * 1.57f * 0.5f;
        set_line_mask(LINE_SENSOR_MASK);
        move_encoders(-turn_distance_mm, turn_distance_mm);
        control_tick(10U);
        confirm_line();
        assert(get_status().state == LINE_FOLLOW_CORNER_TURNING); /* 宽线不结束旋转。 */

        set_line_mask(0x04U);
        control_tick(10U);
        if (LINE_FOLLOW_STABLE_SAMPLES > 1U) {
            assert(get_status().state == LINE_FOLLOW_CORNER_TURNING);
        }
        confirm_line();
        confirm_line();
        assert(get_status().state == LINE_FOLLOW_TRACKING);
        assert_close(get_status().linear_speed_mm_s, LINE_FOLLOW_FORWARD_SPEED_MM_S);
        assert_close(get_status().angular_speed_rad_s, 0.0f);
    }
}

/** test_corner_timeout：验证进弯无里程、转向超时或超角后继续找线。参数及返回：无。 */
static void test_corner_timeout(void) {
    approach_corner(0x07U);
    control_tick(LINE_FOLLOW_CORNER_APPROACH_TIMEOUT_MS);
    assert(get_status().state == LINE_FOLLOW_SEARCHING);
    assert(get_status().linear_speed_mm_s > 0.0f);

    for (unsigned int timeout = 0U; timeout < 2U; ++timeout) {
        approach_corner(0x07U);
        move_encoders(LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM, LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM);
        control_tick(10U);
        control_tick(10U);
        assert(get_status().state == LINE_FOLLOW_CORNER_TURNING);
        if (timeout != 0U) {
            control_tick(LINE_FOLLOW_CORNER_TURN_TIMEOUT_MS);
        } else {
            float turn_distance_mm = CHASSIS_TRACK_WIDTH_MM *
                                     (LINE_FOLLOW_CORNER_MAX_TURN_RAD + 0.1f) * 0.5f;
            move_encoders(-turn_distance_mm, turn_distance_mm);
            control_tick(10U);
            control_tick(10U);
        }
        assert(get_status().state == LINE_FOLLOW_SEARCHING);
        assert(get_status().linear_speed_mm_s > 0.0f);
        assert_close(get_status().angular_speed_rad_s, 0.0f);
    }
}

/** test_corner_outer_then_lost：外探头和中间探头之间有间隙时，丢线后仍能进弯。 */
static void test_corner_outer_then_lost(void) {
    reset_fixture();
    app_line_follow_start();
    confirm_line();

    set_line_mask(0x10U);
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_TRACKING);
    set_line_mask(0U);
    confirm_line();
    assert(get_status().state == LINE_FOLLOW_CORNER_APPROACH);

    move_encoders(LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM + 1.0f,
                  LINE_FOLLOW_CORNER_SENSOR_AHEAD_MM + 1.0f);
    control_tick(10U);
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_CORNER_TURNING);
    assert(get_status().angular_speed_rad_s < 0.0f);
    app_line_follow_stop();
    control_tick(10U);
    assert(get_status().state == LINE_FOLLOW_DISABLED);
    assert_stopped();
}

/** test_corner_requires_side：双侧宽线与短暂外探头抖动仍按普通丢线处理。参数及返回：无。 */
static void test_corner_requires_side(void) {
    const uint8_t masks[] = {LINE_SENSOR_MASK, 0x0FU, 0x01U};
    for (size_t i = 0; i < sizeof(masks) / sizeof(masks[0]); ++i) {
        reset_fixture();
        app_line_follow_start();
        confirm_line();

        set_line_mask(masks[i]);
        control_tick(10U);
        if (i < 2U) {
            confirm_line();
        }
        set_line_mask(0U);
        for (unsigned int sample = 0U; sample < LINE_FOLLOW_LOST_CONFIRM_SAMPLES; ++sample) {
            control_tick(10U);
        }
        assert(get_status().state == LINE_FOLLOW_SEARCHING);
        assert(get_status().linear_speed_mm_s > 0.0f);
    }
}

/** main：运行真实循迹和底盘源码的主机回归。参数：无。返回：成功为 0。 */
int main(void) {
    test_gpio_mapping();
    test_start_stop_and_manual_mode();
    test_all_patterns();
    test_segment_selection();
    test_debounce_reacquisition_and_sampling();
    test_search_continues();
    test_wide_at_start_and_during_search();
    test_corner_turn();
    test_corner_timeout();
    test_corner_outer_then_lost();
    test_corner_requires_side();
    puts("PASS: line patterns, wide passage, corner turns, steering, search, stops, debounce and manual mode");
    return 0;
}
