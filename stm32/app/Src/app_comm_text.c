/**
 * @file    app_comm_text.c
 * @brief   串口文本调参命令解析与轻量化定点格式化输出
 *
 * 为避免在无硬件 FPU 的 STM32F103C8T6 上链接 newlib-nano 的 _printf_float、
 * snprintf 与 strtof（合计占用 15~22 KB Flash），本文件全部采用纯单精度浮点
 * 与整数定点算法实现数字解析和文本拼接，对外输出格式与原版完全兼容。
 */
#include "app_comm_text.h"
#include "protocol.h"

#include <math.h>
#include <string.h>

/** text_writer_t：有界文本追加器，负责安全拼接字符并保留结尾 NUL 空间。 */
typedef struct {
    char *buf;       /* 目标输出缓冲区指针。 */
    size_t capacity; /* 目标缓冲区总容量（含结尾 NUL）。 */
    size_t length;   /* 当前已写入的有效字符数。 */
    bool overflow;   /* 写入过程中是否发生容量不足。 */
} text_writer_t;

/**
 * writer_init：初始化有界文本追加器。
 * writer：追加器指针；buf：目标缓冲；capacity：总容量。返回：无。
 */
static void writer_init(text_writer_t *writer, char *buf, size_t capacity) {
    writer->buf = buf;
    writer->capacity = capacity;
    writer->length = 0U;
    writer->overflow = (buf == NULL || capacity == 0U);
}

/**
 * writer_append_char：向缓冲追加单个字符，始终为末尾 NUL 预留 1 字节。
 * writer：追加器指针；ch：待追加字符。返回：无。
 */
static void writer_append_char(text_writer_t *writer, char ch) {
    if (writer->overflow) {
        return;
    }
    if (writer->length + 1U >= writer->capacity) {
        writer->overflow = true;
        return;
    }
    writer->buf[writer->length++] = ch;
}

/**
 * writer_append_str：向缓冲追加以 NUL 结尾的常量字符串。
 * writer：追加器指针；text：待追加字符串。返回：无。
 */
static void writer_append_str(text_writer_t *writer, const char *text) {
    if (text == NULL) {
        return;
    }
    while (*text != '\0' && !writer->overflow) {
        writer_append_char(writer, *text++);
    }
}

/**
 * writer_append_uint：向缓冲追加无符号十进制整数。
 * writer：追加器指针；value：待转换的非负整数。返回：无。
 */
static void writer_append_uint(text_writer_t *writer, uint32_t value) {
    char digits[10]; /* uint32_t 最大 10 位十进制数。 */
    size_t count = 0U;
    do {
        digits[count++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value > 0U);

    while (count > 0U) {
        writer_append_char(writer, digits[--count]);
    }
}

/**
 * writer_append_fixed：将单精度浮点数按定点整数缩放后追加到文本缓冲。
 * writer：追加器指针；value：待格式化单精度浮点值；
 * decimals：保留小数位数（支持 1～4）；trim_zeros：true 时去除小数尾随 0 和多余小数点。
 * 返回：无。
 */
static void writer_append_fixed(text_writer_t *writer, float value, uint8_t decimals,
                                bool trim_zeros) {
    static const uint32_t scale_table[5] = {1U, 10U, 100U, 1000U, 10000U};
    if (decimals > 4U) {
        decimals = 4U;
    }
    uint32_t scale = scale_table[decimals];
    float scale_f = (float)scale;

    if (!isfinite(value)) {
        writer_append_char(writer, '0');
        if (!trim_zeros && decimals > 0U) {
            writer_append_char(writer, '.');
            for (uint8_t idx = 0U; idx < decimals; ++idx) {
                writer_append_char(writer, '0');
            }
        }
        return;
    }

    bool negative = value < 0.0f;
    float abs_value = negative ? -value : value;
    /* 防止极端大数转 uint32_t 溢出：限幅到安全上界。 */
    float max_abs = 2000000000.0f / scale_f;
    if (abs_value > max_abs) {
        abs_value = max_abs;
    }
    uint32_t scaled = (uint32_t)(abs_value * scale_f + 0.5f);
    if (negative && scaled > 0U) {
        writer_append_char(writer, '-');
    }

    uint32_t int_part = scaled / scale;
    uint32_t frac_part = scaled % scale;
    writer_append_uint(writer, int_part);

    if (decimals == 0U || (trim_zeros && frac_part == 0U)) {
        return;
    }

    char frac_digits[4];
    for (uint8_t idx = decimals; idx > 0U; --idx) {
        frac_digits[idx - 1U] = (char)('0' + (frac_part % 10U));
        frac_part /= 10U;
    }
    uint8_t emit_len = decimals;
    if (trim_zeros) {
        while (emit_len > 0U && frac_digits[emit_len - 1U] == '0') {
            --emit_len;
        }
    }
    if (emit_len > 0U) {
        writer_append_char(writer, '.');
        for (uint8_t idx = 0U; idx < emit_len; ++idx) {
            writer_append_char(writer, frac_digits[idx]);
        }
    }
}

/**
 * writer_finish：写入结尾 NUL 并返回写入字节数；溢出时返回 0。
 * writer：追加器指针。返回：有效长度，失败返回 0。
 */
static size_t writer_finish(text_writer_t *writer) {
    if (writer->overflow) {
        if (writer->buf != NULL && writer->capacity > 0U) {
            writer->buf[0] = '\0';
        }
        return 0U;
    }
    writer->buf[writer->length] = '\0';
    return writer->length;
}

bool app_comm_text_feed(comm_text_rx_t *rx, uint8_t byte, bool at_frame_boundary, char **line) {
    *line = NULL;
    if (byte == PROTO_SOF1) {
        /* 允许二进制帧打断一条漏了结束符的文本命令。 */
        rx->receiving = false;
        return false;
    }
    if (byte == '!' && (at_frame_boundary || rx->receiving)) {
        rx->length = 0U;
        rx->discard = false;
        rx->receiving = true;
        return true;
    }
    if (!rx->receiving) {
        return false;
    }

    if (byte == '#' || byte == '\r' || byte == '\n') {
        rx->receiving = false;
        if (!rx->discard) {
            rx->line[rx->length] = '\0';
            *line = rx->line;
        }
        return true;
    }
    if (rx->discard || rx->length >= sizeof(rx->line) - 1U ||
        ((byte < ' ' || byte > '~') && byte != '\t')) {
        rx->discard = true;
        return true;
    }
    rx->line[rx->length++] = (char)byte;
    return true;
}

/**
 * parse_number：纯单精度十进制数字解析，替代标准库 strtof 以节省 Flash。
 * token：单个字段字符串（支持可选 +/- 号、整数与小数点）；value：输出有限单精度浮点数。
 * 返回：true 表示整串合法且为有限实数，false 表示非法（如 nan/inf/空串/含杂字符）。
 */
static bool parse_number(const char *token, float *value) {
    if (token == NULL || value == NULL || *token == '\0') {
        return false;
    }
    const char *cursor = token;
    bool negative = false;
    if (*cursor == '-') {
        negative = true;
        ++cursor;
    } else if (*cursor == '+') {
        ++cursor;
    }

    uint32_t int_part = 0U;
    float int_overflow_f = 0.0f;
    bool use_float_int = false;
    uint32_t frac_part = 0U;
    uint32_t frac_div = 1U;
    bool has_digit = false;

    while (*cursor >= '0' && *cursor <= '9') {
        uint32_t digit = (uint32_t)(*cursor - '0');
        has_digit = true;
        if (!use_float_int && int_part <= 400000000U) {
            int_part = int_part * 10U + digit;
        } else {
            if (!use_float_int) {
                int_overflow_f = (float)int_part;
                use_float_int = true;
            }
            int_overflow_f = int_overflow_f * 10.0f + (float)digit;
        }
        ++cursor;
    }

    if (*cursor == '.') {
        ++cursor;
        while (*cursor >= '0' && *cursor <= '9') {
            uint32_t digit = (uint32_t)(*cursor - '0');
            has_digit = true;
            /* 最多保留 7 位小数精度（float32 有效位数上限），避免 frac_div 溢出。 */
            if (frac_div < 10000000U) {
                frac_part = frac_part * 10U + digit;
                frac_div *= 10U;
            }
            ++cursor;
        }
    }

    if (!has_digit || *cursor != '\0') {
        return false;
    }

    float result = use_float_int ? int_overflow_f : (float)int_part;
    if (frac_part > 0U) {
        result += (float)frac_part / (float)frac_div;
    }
    if (negative) {
        result = -result;
    }
    if (!isfinite(result)) {
        return false;
    }
    *value = result;
    return true;
}

comm_text_command_t app_comm_text_parse(char *line) {
    comm_text_command_t command = {0};
    char *tokens[5];
    size_t count = 0U;
    char *cursor = line;

    /* 轻量原地按空格/Tab 分词，替代 strtok 减少库依赖。 */
    while (cursor != NULL && *cursor != '\0') {
        while (*cursor == ' ' || *cursor == '\t') {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        if (count == sizeof(tokens) / sizeof(tokens[0])) {
            return command;
        }
        tokens[count++] = cursor;
        while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t') {
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor++ = '\0';
        }
    }
    if (count == 0U) {
        return command;
    }

    if (count == 1U) {
        if (strcmp(tokens[0], "idle") == 0) {
            command.action = COMM_TEXT_IDLE;
        } else if (strcmp(tokens[0], "estop") == 0) {
            command.action = COMM_TEXT_ESTOP;
        } else if (strcmp(tokens[0], "ping") == 0) {
            command.action = COMM_TEXT_PING;
        }
    } else if (count == 2U && strcmp(tokens[0], "plot") == 0) {
        if (strcmp(tokens[1], "on") == 0) {
            command.action = COMM_TEXT_PLOT_ON;
        } else if (strcmp(tokens[1], "off") == 0) {
            command.action = COMM_TEXT_PLOT_OFF;
        }
    } else if (count == 2U && strcmp(tokens[0], "speed") == 0) {
        if (parse_number(tokens[1], &command.speed_mm_s)) {
            command.action = COMM_TEXT_SPEED;
        }
    } else if (count == 2U && strcmp(tokens[0], "pid") == 0 && strcmp(tokens[1], "get") == 0) {
        command.action = COMM_TEXT_PID_GET;
    } else if (count == 5U && strcmp(tokens[0], "pid") == 0) {
        if (strcmp(tokens[1], "left") == 0) {
            command.wheel = MOTOR_LEFT;
        } else if (strcmp(tokens[1], "right") == 0) {
            command.wheel = MOTOR_RIGHT;
        } else if (strcmp(tokens[1], "both") == 0) {
            command.wheel = MOTOR_COUNT;
        } else {
            return command;
        }
        if (parse_number(tokens[2], &command.gains.kp) &&
            parse_number(tokens[3], &command.gains.ki) &&
            parse_number(tokens[4], &command.gains.kd)) {
            command.action = COMM_TEXT_PID_SET;
        }
    }
    return command;
}

size_t app_comm_text_plot(char *out, size_t capacity, float left_target, float left_actual,
                          float right_target, float right_actual, uint8_t raw_line_levels,
                          uint8_t filtered_line_mask, float line_error, uint8_t line_state) {
    text_writer_t writer;
    writer_init(&writer, out, capacity);

    writer_append_str(&writer, "left_target=");
    writer_append_fixed(&writer, left_target, 2U, false);
    writer_append_str(&writer, ",left_actual=");
    writer_append_fixed(&writer, left_actual, 2U, false);
    writer_append_str(&writer, ",right_target=");
    writer_append_fixed(&writer, right_target, 2U, false);
    writer_append_str(&writer, ",right_actual=");
    writer_append_fixed(&writer, right_actual, 2U, false);

    static const char *const line_keys[5] = {
        ",line_out1=", ",line_out2=", ",line_out3=", ",line_out4=", ",line_out5=",
    };
    for (uint8_t idx = 0U; idx < 5U; ++idx) {
        writer_append_str(&writer, line_keys[idx]);
        writer_append_char(&writer, ((raw_line_levels >> idx) & 1U) ? '1' : '0');
    }

    writer_append_str(&writer, ",line_filt=");
    writer_append_uint(&writer, (uint32_t)(filtered_line_mask & 0x1FU));
    writer_append_str(&writer, ",line_err=");
    writer_append_fixed(&writer, line_error, 2U, false);
    writer_append_str(&writer, ",line_state=");
    writer_append_uint(&writer, (uint32_t)line_state);
    writer_append_char(&writer, '\n');

    return writer_finish(&writer);
}

size_t app_comm_text_format_pid(char *out, size_t capacity, const pid_gains_t *left,
                                const pid_gains_t *right) {
    if (left == NULL || right == NULL) {
        return 0U;
    }
    text_writer_t writer;
    writer_init(&writer, out, capacity);

    writer_append_str(&writer, "OK PID left kp(");
    writer_append_fixed(&writer, left->kp, 4U, true);
    writer_append_str(&writer, ") ki(");
    writer_append_fixed(&writer, left->ki, 4U, true);
    writer_append_str(&writer, ") kd(");
    writer_append_fixed(&writer, left->kd, 4U, true);
    writer_append_str(&writer, ") right kp(");
    writer_append_fixed(&writer, right->kp, 4U, true);
    writer_append_str(&writer, ") ki(");
    writer_append_fixed(&writer, right->ki, 4U, true);
    writer_append_str(&writer, ") kd(");
    writer_append_fixed(&writer, right->kd, 4U, true);
    writer_append_str(&writer, ")\n");

    return writer_finish(&writer);
}
