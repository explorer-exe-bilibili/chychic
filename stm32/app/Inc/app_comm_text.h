#ifndef APP_COMM_TEXT_H
#define APP_COMM_TEXT_H

#include "motor_types.h"
#include "pid.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    char line[80];     /* 文本命令缓冲，不含起止符。 */
    size_t length;     /* 已接收的字符数。 */
    bool receiving;    /* 在二进制帧外收到了文本起始符。 */
    bool discard;      /* 本条命令过长或含无效字符。 */
} comm_text_rx_t;

typedef enum {
    COMM_TEXT_INVALID = 0,
    COMM_TEXT_PLOT_ON,
    COMM_TEXT_PLOT_OFF,
    COMM_TEXT_PID_GET,
    COMM_TEXT_PID_SET,
    COMM_TEXT_SPEED,
    COMM_TEXT_IDLE,
    COMM_TEXT_ESTOP,
    COMM_TEXT_PING,
} comm_text_action_t;

typedef struct {
    comm_text_action_t action;
    motor_id_t wheel;  /* PID_SET 的轮编号，MOTOR_COUNT 表示同时设置双轮。 */
    pid_gains_t gains;  /* PID_SET 的三个增益。 */
    float speed_mm_s;  /* SPEED 指令的直行速度，毫米/秒。 */
} comm_text_command_t;

/**
 * 收一个字节。rx 为文本接收状态，at_frame_boundary 表示二进制解析器在等帧头。
 * line 为输出，命令完整时指向 NUL 结尾的缓冲。返回 true 表示该字节已由文本接收器消费。
 */
bool app_comm_text_feed(comm_text_rx_t *rx, uint8_t byte, bool at_frame_boundary, char **line);

/** 解析 line 中的命令。line 内容会被分词；返回动作及其参数。 */
comm_text_command_t app_comm_text_parse(char *line);

/**
 * app_comm_text_plot：将左右轮目标/实测速度（mm/s）与循迹原始/滤波状态格式化为一行文本。
 * 采用整数定点转换输出两位小数，避免链接 _printf_float 占用大量 Flash。
 * out/capacity：输出缓冲及容量；其余参数分别为轮速与循迹状态。
 * 返回：写入字节数（不含结尾 NUL）；容量不足时返回 0。
 */
size_t app_comm_text_plot(char *out, size_t capacity, float left_target, float left_actual,
                          float right_target, float right_actual, uint8_t raw_line_levels,
                          uint8_t filtered_line_mask, float line_error, uint8_t line_state);

/**
 * app_comm_text_format_pid：将左右轮速度环 PID 参数格式化为文本应答行。
 * 使用整数定点格式化并自动去除小数尾随零，避免依赖浮点 printf。
 * out/capacity：输出缓冲及容量；left/right：左右轮 PID 参数指针（不可为 NULL）。
 * 返回：写入字节数（不含结尾 NUL）；参数无效或容量不足时返回 0。
 */
size_t app_comm_text_format_pid(char *out, size_t capacity, const pid_gains_t *left,
                                const pid_gains_t *right);

#endif
