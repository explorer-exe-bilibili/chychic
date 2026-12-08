"""上下位机通信协议 —— 与 stm32/app/Src/protocol.c 严格对应。

帧格式（大端）

    0xAA 0x55 | SEQ | CMD | LEN | PAYLOAD(LEN) | CRC_H | CRC_L

CRC16 = CCITT-FALSE (poly=0x1021, init=0xFFFF)，覆盖 SEQ..PAYLOAD。
详见 robot/docs/protocol.md
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

SOF1 = 0xAA
SOF2 = 0x55
MAX_PAYLOAD = 64

# --- 上位机 -> 下位机 -------------------------------------------------------
CMD_VEL = 0x10
CMD_MODE = 0x11
CMD_ESTOP = 0x12
CMD_PING = 0x13
CMD_LIFT_SET_ZERO = 0x14  # 空，当前位置设为零点
CMD_LIFT_MOVE = 0x15      # <uint16 target_mm>
CMD_LIFT_STOP = 0x16      # 空
CMD_LIFT_CONFIG = 0x17    # <float32 counts_per_mm, uint16 max_height_mm>
CMD_LF_SPEED = 0x18       # <float32 forward_mm_s>，运行中改循迹前进速度
CMD_LIFT_JOG = 0x19       # <int16 pwm_permille>，手动点动，300ms 不重发就自停

# --- 下位机 -> 上位机 -------------------------------------------------------
FB_STATE = 0x80
FB_ACK = 0x81
FB_LIFT_STATE = 0x82
#: 桥自己产生的 IMU 遥测（手机陀螺仪/加速度计，不来自 MCU）
FB_IMU = 0x83

# --- mode ------------------------------------------------------------------
# 语义对应 MCU 的 app_line_follow / chassis 接口：
#   IDLE        电机断使能，可手推
#   LINE_FOLLOW MCU 自主循迹（上位机不下发速度，只切模式）
#   MANUAL      听 CMD_VEL，用于 A 区绕行、C 区对中这类"脱离黑线"的动作
#   ESTOP       立即刹车并锁死，必须显式切回 IDLE 才解除
MODE_IDLE = 0
MODE_LINE_FOLLOW = 1
MODE_MANUAL = 2
MODE_ESTOP = 3

#: 兼容旧名
MODE_RUN = MODE_LINE_FOLLOW
MODE_CALIB = MODE_IDLE

# status 位
ST_ENCODER = 1 << 0
ST_LOW_VOLT = 1 << 1
ST_WATCHDOG = 1 << 2
ST_ESTOP = 1 << 3
ST_STALL = 1 << 4

#: FB_STATE 的 payload 布局，必须和 MCU 侧打包函数逐字节一致（大端）：
#:   tick_ms(u32) mode(u8) lf_state(u8) line_mask(u8)
#:   lf_error(f32) v_cmd(f32) w_cmd(f32) v_l(f32) v_r(f32)
#:   enc_l(i32) enc_r(i32) status(u8)
_STATE_FMT = ">IBBBfffffiiB"
_STATE_SIZE = struct.calcsize(_STATE_FMT)
assert _STATE_SIZE == 36, _STATE_SIZE

#: FB_LIFT_STATE 的 payload 布局（20 字节），和 MCU 的 proto_build_lift_state 一致：
#:   tick_ms(u32) position_mm(f32) target_mm(u16) encoder_count(i32)
#:   state(u8) fault(u8) flags(u8) last_cmd(u8) last_cmd_seq(u8) result(u8)
_LIFT_STATE_FMT = ">IfHiBBBBBB"
_LIFT_STATE_SIZE = struct.calcsize(_LIFT_STATE_FMT)
assert _LIFT_STATE_SIZE == 20, _LIFT_STATE_SIZE
LIFT_FLAG_CONFIGURED = 1 << 0
LIFT_FLAG_REFERENCED = 1 << 1

#: 循迹状态，对应 MCU 的 line_follow_state_t
LF_DISABLED = 0
LF_ACQUIRING = 1
LF_TRACKING = 2
LF_LOST = 3
LF_WIDE_LINE = 4
LF_AMBIGUOUS = 5
LF_SEARCHING = 6
LF_CORNER_APPROACH = 7
LF_CORNER_TURNING = 8

LF_STATE_CN = {
    LF_DISABLED: "未启用",
    LF_ACQUIRING: "找线中",
    LF_TRACKING: "循迹中",
    LF_LOST: "丢线",
    LF_WIDE_LINE: "宽线",
    LF_AMBIGUOUS: "多线段",
    LF_SEARCHING: "低速找线",
    LF_CORNER_APPROACH: "直角进弯",
    LF_CORNER_TURNING: "直角转向",
}


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE，和 STM32 侧的位运算实现逐位一致。"""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode(cmd: int, payload: bytes = b"", seq: int = 0) -> bytes:
    """组一帧。seq 由调用方维护，0-255 回绕。"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too long: {len(payload)}")
    body = bytes((seq & 0xFF, cmd & 0xFF, len(payload))) + payload
    crc = crc16_ccitt(body)
    return bytes((SOF1, SOF2)) + body + bytes((crc >> 8, crc & 0xFF))


def encode_vel(v: float, w: float, seq: int = 0) -> bytes:
    return encode(CMD_VEL, struct.pack(">ff", v, w), seq)


def encode_mode(mode: int, seq: int = 0) -> bytes:
    return encode(CMD_MODE, struct.pack(">B", mode), seq)


def encode_estop(seq: int = 0) -> bytes:
    return encode(CMD_ESTOP, b"", seq)


def encode_ping(seq: int = 0) -> bytes:
    return encode(CMD_PING, b"", seq)


def encode_vel_mm(v_mm_s: float, w_rad_s: float, seq: int = 0) -> bytes:
    """车速指令。单位 mm/s + rad/s，和 MCU 的 chassis_set_velocity 一致。"""
    return encode(CMD_VEL, struct.pack(">ff", v_mm_s, w_rad_s), seq)


def encode_lift_config(counts_per_mm: float, max_height_mm: int, seq: int = 0) -> bytes:
    """标定指令。max_height_mm 是软件行程上限，超出 uint16 会被截断。"""
    return encode(
        CMD_LIFT_CONFIG,
        struct.pack(">fH", counts_per_mm, max(0, min(0xFFFF, int(max_height_mm)))),
        seq,
    )


def encode_lift_set_zero(seq: int = 0) -> bytes:
    """把当前位置记作零点。换电机/换丝杆后必须重新做。"""
    return encode(CMD_LIFT_SET_ZERO, b"", seq)


def encode_lift_move(target_mm: int, seq: int = 0) -> bytes:
    """把升降台移动到指定高度（毫米）。"""
    value = max(0, min(0xFFFF, int(target_mm)))
    return encode(CMD_LIFT_MOVE, struct.pack(">H", value), seq)


def encode_lift_stop(seq: int = 0) -> bytes:
    return encode(CMD_LIFT_STOP, b"", seq)


def encode_lf_speed(speed_mm_s: float, seq: int = 0) -> bytes:
    """改下位机循迹模块的前进速度。单位 mm/s，越界由固件忽略。"""
    return encode(CMD_LF_SPEED, struct.pack(">f", float(speed_mm_s)), seq)


def encode_lift_jog(pwm_permille: int, seq: int = 0) -> bytes:
    """手动点动升降电机：有符号千分比，正上升、负下降。

    不需要标定和设零，用来验证电机、接线和极性。固件 300ms 内收不到
    新指令会自动停，所以按住时要按 10Hz 重发。
    """
    value = max(-1000, min(1000, int(pwm_permille)))
    return encode(CMD_LIFT_JOG, struct.pack(">h", value), seq)


#: 升降状态，对应 MCU 的 lift_state_t
LIFT_UNREFERENCED = 0
LIFT_IDLE = 1
LIFT_MOVING = 2
LIFT_AT_TARGET = 3
LIFT_FAULT = 4

LIFT_STATE_CN = {
    LIFT_UNREFERENCED: "未设零",
    LIFT_IDLE: "空闲",
    LIFT_MOVING: "运行中",
    LIFT_AT_TARGET: "到位",
    LIFT_FAULT: "故障",
}

#: 故障码，对应 MCU 的 lift_fault_t
LIFT_FAULT_CN = {
    0: "无",
    1: "无进展",
    2: "方向错",
    3: "超行程",
    4: "超时",
    5: "急停",
    6: "失联",
    7: "过冲",
}

#: 指令执行结果，对应 MCU 的 lift_command_result_t
LIFT_RESULT_CN = {
    0: "接受",
    1: "忙",
    2: "参数无效",
    3: "未标定",
    4: "未设零",
    5: "急停中",
}


@dataclass(frozen=True)
class LiftState:
    """丝杆反馈。referenced 为真时，position_mm 表示相对手动零点的高度。"""

    tick_ms: int
    position_mm: float
    target_mm: int
    encoder_count: int
    state: int
    fault: int
    flags: int
    last_cmd: int
    last_cmd_seq: int
    result: int

    @property
    def configured(self) -> bool:
        return bool(self.flags & LIFT_FLAG_CONFIGURED)

    @property
    def referenced(self) -> bool:
        """是否已标定过零点。没标定的话 position_mm 不可信。"""
        return bool(self.flags & LIFT_FLAG_REFERENCED)

    @property
    def state_name(self) -> str:
        return LIFT_STATE_CN.get(self.state, f"未知({self.state})")

    @property
    def fault_name(self) -> str:
        return LIFT_FAULT_CN.get(self.fault, f"未知({self.fault})")

    def describe(self) -> str:
        text = (
            f"升降 {self.state_name:<3} pos={self.position_mm:+.1f}mm "
            f"target={self.target_mm}mm enc={self.encoder_count} "
            f"{'已标定' if self.referenced else '未标定'}"
        )
        if self.fault:
            text += f" 故障={self.fault_name}"
        return text


def parse_lift_state(payload: bytes) -> LiftState | None:
    if len(payload) != _LIFT_STATE_SIZE:
        return None
    return LiftState(*struct.unpack(_LIFT_STATE_FMT, payload))

#: FB_IMU 的 payload：t_ms(u32) + 陀螺 3×f32(rad/s) + 加速度 3×f32(m/s²)
_IMU_FMT = ">Iffffff"
_IMU_SIZE = struct.calcsize(_IMU_FMT)
assert _IMU_SIZE == 28, _IMU_SIZE


@dataclass(frozen=True)
class ImuState:
    """手机 IMU 一拍。手机坐标系，单位 rad/s 和 m/s²。"""

    tick_ms: int
    gx: float
    gy: float
    gz: float
    ax: float
    ay: float
    az: float


def parse_imu(payload: bytes) -> ImuState | None:
    """解析 FB_IMU。长度不对返回 None。"""
    if len(payload) != _IMU_SIZE:
        return None
    return ImuState(*struct.unpack(_IMU_FMT, payload))


def encode_imu(tick_ms: int, gx: float, gy: float, gz: float,
               ax: float, ay: float, az: float, seq: int = 0) -> bytes:
    """组一帧 FB_IMU（测试/回放用；真数据由手机 App 产生）。"""
    return encode(FB_IMU, struct.pack(_IMU_FMT, tick_ms & 0xFFFFFFFF,
                                      gx, gy, gz, ax, ay, az), seq)



@dataclass(frozen=True)
class State:
    """FB_STATE 解码结果。

    速度单位是 **mm/s**（和 MCU 的 chassis 接口一致），不是上位机内部的 m/s。
    跨层时用 ``v_m_s`` 换算，别把 ``v_l`` 直接塞进控制器。
    """

    tick_ms: int
    mode: int
    lf_state: int
    line_mask: int
    lf_error: float
    v_cmd: float  # 车体线速度目标 mm/s
    w_cmd: float  # 车体角速度目标 rad/s
    v_l: float  # 左轮实际 mm/s
    v_r: float  # 右轮实际 mm/s
    enc_l: int
    enc_r: int
    status: int

    # -- 兼容旧调用 ---------------------------------------------------
    @property
    def ir(self) -> int:
        """五路红外归一化位图（bit0 最左，1 = 黑线）。"""
        return self.line_mask

    @property
    def v_m_s(self) -> float:
        """车体线速度，m/s。"""
        return (self.v_l + self.v_r) * 0.5 / 1000.0

    @property
    def v(self) -> float:
        """``v_m_s`` 的别名，给旧日志代码用。"""
        return self.v_m_s

    def w_rad_s(self, wheel_base_m: float) -> float:
        """由左右轮速反算角速度，rad/s。"""
        if wheel_base_m <= 0:
            return 0.0
        return (self.v_r - self.v_l) / 1000.0 / wheel_base_m

    @property
    def ir_bits(self) -> list[bool]:
        """五路红外，从左到右。"""
        return [bool(self.line_mask & (1 << i)) for i in range(5)]

    @property
    def lf_state_name(self) -> str:
        return LF_STATE_CN.get(self.lf_state, f"未知({self.lf_state})")

    @property
    def watchdog_tripped(self) -> bool:
        return bool(self.status & ST_WATCHDOG)

    @property
    def estop(self) -> bool:
        return bool(self.status & ST_ESTOP)

    def describe(self) -> str:
        bits = "".join("1" if b else "0" for b in self.ir_bits)
        return (
            f"t={self.tick_ms:>7} mode={self.mode} {self.lf_state_name:<4} "
            f"线={bits} err={self.lf_error:+.2f} "
            f"轮=({self.v_l:+.0f},{self.v_r:+.0f})mm/s st=0x{self.status:02x}"
        )


class Decoder:
    """流式解析器：喂任意切分的字节，吐出完整的 (cmd, payload)。

    解析器对垃圾数据免疫：任何时候失步都会重新找 0xAA 0x55。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.frames = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self._buf.extend(data)
        out: list[tuple[int, bytes]] = []

        while True:
            start = self._buf.find(b"\xAA\x55")
            if start < 0:
                # 没有帧头，只保留可能是半个帧头的一个字节
                if len(self._buf) > 1:
                    del self._buf[: len(self._buf) - 1]
                break
            if start:
                del self._buf[:start]

            if len(self._buf) < 5:
                break  # 头部都不齐

            length = self._buf[4]
            if length > MAX_PAYLOAD:
                del self._buf[:2]  # 假帧头，跳过继续找
                continue

            total = 7 + length  # 2 SOF + 3 头 + payload + 2 CRC
            if len(self._buf) < total:
                break  # 等后续字节

            body = bytes(self._buf[2 : 5 + length])
            crc_rx = (self._buf[5 + length] << 8) | self._buf[6 + length]
            if crc16_ccitt(body) != crc_rx:
                self.crc_errors += 1
                del self._buf[:2]
                continue

            seq, cmd = body[0], body[1]
            del seq  # 目前不用于重排，保留给丢帧统计
            out.append((cmd, body[3:]))
            self.frames += 1
            del self._buf[:total]

        return out


def parse_state(payload: bytes) -> State | None:
    if len(payload) != _STATE_SIZE:
        return None
    return State(*struct.unpack(_STATE_FMT, payload))
