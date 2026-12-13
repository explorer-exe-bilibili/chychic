#include "app_comm_text.h"
#include "protocol.h"

#include <assert.h>
#include <string.h>

/** 将 data 中的 length 个字节交给实际解析器，返回收齐的最后一条文本命令。 */
static comm_text_command_t feed(comm_text_rx_t *rx, proto_t *binary, const void *data,
                                size_t length) {
    const uint8_t *bytes = data;
    comm_text_command_t command = {0};
    for (size_t index = 0; index < length; ++index) {
        char *line;
        if (app_comm_text_feed(rx, bytes[index], binary->state == PS_SOF1, &line)) {
            if (line != NULL) {
                command = app_comm_text_parse(line);
            }
        } else {
            proto_feed(binary, bytes[index]);
        }
    }
    return command;
}

/** 验证网页所用的命令、分片、结束符和错误参数。 */
static void test_commands(void) {
    comm_text_rx_t rx = {0};
    proto_t binary;
    proto_init(&binary, NULL);
    const char first[] = "!pl";
    const char last[] = "ot on#";
    assert(feed(&rx, &binary, first, strlen(first)).action == COMM_TEXT_INVALID);
    assert(feed(&rx, &binary, last, strlen(last)).action == COMM_TEXT_PLOT_ON);

    const char pid[] = "!pid both 0.25 0.1 0\r\n";
    comm_text_command_t command = feed(&rx, &binary, pid, strlen(pid));
    assert(command.action == COMM_TEXT_PID_SET && command.wheel == MOTOR_COUNT);
    assert(command.gains.kp == 0.25f && command.gains.ki == 0.1f && command.gains.kd == 0.0f);

    const char invalid[] = "!pid left nan 0 0#";
    assert(feed(&rx, &binary, invalid, strlen(invalid)).action == COMM_TEXT_INVALID);
    const char speed[] = "!speed -100#";
    command = feed(&rx, &binary, speed, strlen(speed));
    assert(command.action == COMM_TEXT_SPEED && command.speed_mm_s == -100.0f);
    const char idle[] = "!idle#";
    assert(feed(&rx, &binary, idle, strlen(idle)).action == COMM_TEXT_IDLE);
}

/** 验证二进制有效载荷里的文本命令不会被执行，并能打断未完成的文本命令。 */
static void test_binary_interleaving(void) {
    comm_text_rx_t rx = {0};
    proto_t binary;
    proto_init(&binary, NULL);
    uint8_t frame[] = {0xAA, 0x55, 0x21, CMD_VEL, 8, '!', 'i', 'd', 'l', 'e', '#', 0, 0, 0, 0};
    uint16_t crc = proto_crc16(&frame[2], 11);
    frame[13] = (uint8_t)(crc >> 8);
    frame[14] = (uint8_t)crc;
    const char incomplete[] = "!speed ";
    (void)feed(&rx, &binary, incomplete, strlen(incomplete));
    assert(feed(&rx, &binary, frame, sizeof(frame)).action == COMM_TEXT_INVALID);
    assert(binary.rx_frames == 1U);
    const char ping[] = "!ping#";
    assert(feed(&rx, &binary, ping, strlen(ping)).action == COMM_TEXT_PING);
}

/** 验证四路轮速、五路原始电平与滤波状态的字段顺序，以及输出缓冲边界。 */
static void test_plot_format(void) {
    const char expected[] = "left_target=100.00,left_actual=92.50,"
                            "right_target=-100.00,right_actual=-94.25,"
                            "line_out1=1,line_out2=0,line_out3=0,line_out4=1,line_out5=0,"
                            "line_filt=4,line_err=-0.50,line_state=2\n";
    char line[sizeof(expected)];
    size_t length = app_comm_text_plot(line, sizeof(line), 100.0f, 92.5f, -100.0f, -94.25f, 0x09U,
                                       0x04U, -0.5f, 2U);
    assert(length == sizeof(expected) - 1U);
    assert(strcmp(line, expected) == 0);
    assert(app_comm_text_plot(line, length, 100.0f, 92.5f, -100.0f, -94.25f, 0x09U, 0x04U, -0.5f,
                              2U) == 0);

    const pid_gains_t left = {.kp = 2.0f, .ki = 0.25f, .kd = 0.005f};
    const pid_gains_t right = {.kp = 1.5f, .ki = 0.1f, .kd = 0.0f};
    const char pid_expected[] =
        "OK PID left kp(2) ki(0.25) kd(0.005) right kp(1.5) ki(0.1) kd(0)\n";
    char pid_line[sizeof(pid_expected)];
    size_t pid_len = app_comm_text_format_pid(pid_line, sizeof(pid_line), &left, &right);
    assert(pid_len == sizeof(pid_expected) - 1U);
    assert(strcmp(pid_line, pid_expected) == 0);
    assert(app_comm_text_format_pid(pid_line, pid_len, &left, &right) == 0U);
}

/* 记录检录短帧回调收到的回复字节序列。 */
static uint8_t s_test_replies[8];
static size_t s_test_reply_count;

/** capture_serial_test：记录协议解析器触发的检录单字节回复。reply_byte 为回复码。 */
static void capture_serial_test(uint8_t reply_byte) {
    assert(s_test_reply_count < sizeof(s_test_replies));
    s_test_replies[s_test_reply_count++] = reply_byte;
}

/** 验证检录短帧 AA 01 FF / AA 02 FF、边界容错、载荷防误触发、文本交错与回退行为。 */
static void test_serial_inspection(void) {
    comm_text_rx_t rx = {0};
    proto_t binary;
    const proto_cb_t callbacks = {.on_serial_test = capture_serial_test};
    proto_init(&binary, &callbacks);
    s_test_reply_count = 0U;

    /* 1. 两条标准检录指令及其连续发送 */
    const uint8_t cmd0[] = {0xAA, 0x01, 0xFF};
    const uint8_t cmd1[] = {0xAA, 0x02, 0xFF};
    (void)feed(&rx, &binary, cmd0, sizeof(cmd0));
    (void)feed(&rx, &binary, cmd1, sizeof(cmd1));
    assert(s_test_reply_count == 2U);
    assert(s_test_replies[0] == 0x00U && s_test_replies[1] == 0x01U);
    assert(binary.rx_frames == 0U && binary.crc_errors == 0U);

    /* 2. 非法命令与错误帧尾不应触发回复 */
    const uint8_t invalid_cmds[] = {0xAA, 0x03, 0xFF, 0xAA, 0x00, 0xFF, 0xAA, 0x01, 0xFE, 0xAA,
                                    0x02, 0x00};
    (void)feed(&rx, &binary, invalid_cmds, sizeof(invalid_cmds));
    assert(s_test_reply_count == 2U);

    /* 3. 前导重复 AA、半截检录帧后紧跟新检录帧、半截检录帧后紧跟主协议帧 */
    const uint8_t dup_sof[] = {0xAA, 0xAA, 0x01, 0xFF};
    const uint8_t aborted_then_cmd1[] = {0xAA, 0x01, 0xAA, 0x02, 0xFF};
    (void)feed(&rx, &binary, dup_sof, sizeof(dup_sof));
    (void)feed(&rx, &binary, aborted_then_cmd1, sizeof(aborted_then_cmd1));
    assert(s_test_reply_count == 4U);
    assert(s_test_replies[2] == 0x00U && s_test_replies[3] == 0x01U);

    uint8_t aborted_then_ping[] = {0xAA, 0x01, 0xAA, 0x55, 0x01, CMD_PING, 0x00, 0x00, 0x00};
    uint16_t crc = proto_crc16(&aborted_then_ping[4], 3U);
    aborted_then_ping[7] = (uint8_t)(crc >> 8);
    aborted_then_ping[8] = (uint8_t)crc;
    (void)feed(&rx, &binary, aborted_then_ping, sizeof(aborted_then_ping));
    assert(s_test_reply_count == 4U && binary.rx_frames == 1U);

    /* 4. 主协议二进制载荷内嵌 AA 01 FF / AA 02 FF 不得误触发检录回复 */
    uint8_t payload_frame[] = {0xAA, 0x55, 0x02, CMD_VEL, 8,    0xAA, 0x01, 0xFF,
                               0xAA, 0x02, 0xFF, 0x00,    0x00, 0x00, 0x00};
    crc = proto_crc16(&payload_frame[2], 11U);
    payload_frame[13] = (uint8_t)(crc >> 8);
    payload_frame[14] = (uint8_t)crc;
    (void)feed(&rx, &binary, payload_frame, sizeof(payload_frame));
    assert(s_test_reply_count == 4U && binary.rx_frames == 2U);

    /* 5. 未闭合文本命令可被检录短帧打断，且检录短帧之后可继续接收文本命令 */
    const char partial_text[] = "!speed ";
    (void)feed(&rx, &binary, partial_text, strlen(partial_text));
    (void)feed(&rx, &binary, cmd0, sizeof(cmd0));
    assert(s_test_reply_count == 5U && s_test_replies[4] == 0x00U);
    const char plot_on[] = "!plot on#";
    assert(feed(&rx, &binary, plot_on, strlen(plot_on)).action == COMM_TEXT_PLOT_ON);

    /* 6. 回退兼容：未注册 on_serial_test 回调时，检录短帧被忽略且不干扰后续文本命令 */
    proto_t fallback_binary;
    proto_init(&fallback_binary, NULL);
    comm_text_rx_t fallback_rx = {0};
    const uint8_t prefix_then_text[] = {0xAA, 0x01, '!', 'i', 'd', 'l', 'e', '#'};
    assert(feed(&fallback_rx, &fallback_binary, prefix_then_text, sizeof(prefix_then_text))
               .action == COMM_TEXT_IDLE);
    assert(s_test_reply_count == 5U);
}

int main(void) {
    test_commands();
    test_binary_interleaving();
    test_plot_format();
    test_serial_inspection();
    return 0;
}
