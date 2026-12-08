#ifndef LIFT_CONFIG_H
#define LIFT_CONFIG_H

/* 实测极性：1 表示 CH1 驱动上升。编码器 B 相在上升时若是高电平，将对应宏改成 1。 */
#define LIFT_UP_ON_CH1 1
#define LIFT_ENCODER_UP_B_HIGH 1

/* 初次低速联调的输出和停机参数，按驱动、电机和负载实测调整。 */
/* 30% 带不动 MG310 + T8 丝杆的静摩擦，实测启动要 50% 以上；先给 60%。 */
#define LIFT_RUN_PWM_PERMILLE 600
/* 接近段：原来 30% 在真实负载上带不动——实测去 70mm，走到 65mm（正好是
 * 「目标前 5mm」切换成 300‰ 的位置）就停住，1s 没进展被判成无进展、零点
 * 也被清掉；但同样位置点动给 60% 却能继续往上，说明是接近段力道不够。
 * 改成 50%，同时把接近距离从 5mm 缩到 2mm，减少低占空比的路段。 */
#define LIFT_APPROACH_PWM_PERMILLE 500
#define LIFT_APPROACH_DISTANCE_MM 2.0f
#define LIFT_POSITION_TOLERANCE_MM 0.5f
#define LIFT_MOTION_TIMEOUT_MS 10000U
/* 启动比运行慢，500ms 容易被判成「无进展」而清掉零点，放宽到 1s。 */
#define LIFT_PROGRESS_TIMEOUT_MS 1000U

/* 手动点动的安全时限：这么久没收到新的点动指令就自动停 PWM。
 * 上位机按住按钮时按 10Hz 重发，松手立刻发 0。 */
#define LIFT_JOG_TIMEOUT_MS 300U

#endif
