"""BLE 链路：Windows（或任何装了 bleak 的机器）直接连 DX-BT24，不经过手机。

为什么要有它
    原来的链路是「手机 App 收 BLE → 转 TCP → 上位机连 127.0.0.1:9000」，
    手机一没电整条链就断了。而 BLE 本来是台电脑就能连的，没必要绕。

和别的链路的关系
    对外接口和 SerialLink 完全一致（Link 协议），所以 mcu.py / teleop.py
    不用改一行，只要 --port ble。

线程模型
    bleak 是 asyncio 的，而控制回路是同步的 20~50Hz。所以：
      · 一个后台线程跑 asyncio 事件循环
      · 连接/断线重连都在这条循环里，断了自动重试
      · 写是「投递完就走」，不等回应，绝不阻塞控制回路
      · 收到的字节塞进环形缓冲，poll() 在控制线程里取
"""

from __future__ import annotations

import asyncio
import re
import threading
import time

import protocol as p

#: DX-BT24 默认的透传服务/特征值（常见 FFE0/FFE1 组合）
DEFAULT_SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb"
DEFAULT_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

#: 模块的默认名和地址，扫不到时按这两个找
DEFAULT_NAME = "BT24"
DEFAULT_ADDRESS = "48:87:2D:D0:AC:A1"

_MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")


class BleLink:
    """把 BLE 透传包装成同步的 Link。

    address 给了就连地址，没给就按名字扫。连上之后一直保持，
    断了 2 秒后自动重连，不需要上层干预。
    """

    #: BLE 一个连接间隔只能送一两个包。控制回路按 50Hz 发 CMD_VEL 会把链路
    #: 打满——实测几秒后下位机的遥测就停了（tick 不再变化）。所以速度和心跳
    #: 限到下面这两个频率；模式切换、急停、升降指令不受限，它们很少且要紧。
    MAX_VEL_HZ = 20.0
    MAX_PING_HZ = 5.0

    def __init__(
        self,
        address: str | None = None,
        name: str = DEFAULT_NAME,
        char_uuid: str = DEFAULT_CHAR,
        scan_timeout: float = 8.0,
        connect_timeout: float = 12.0,
        reconnect_delay: float = 2.0,
    ) -> None:
        try:
            from bleak import BleakClient, BleakScanner  # noqa: F401
        except ImportError as exc:  # pragma: no cover
            raise RuntimeError("没装 bleak，先 pip install bleak") from exc

        # 没给地址就先试默认 MAC：扫描要 8 秒，直连只要三四秒。
        # 直连失败再退回扫描，所以换了模块也不会卡死。
        self.address = address or DEFAULT_ADDRESS
        self._scan_allowed = address is None
        self.name = name
        self.char_uuid = char_uuid
        self.scan_timeout = scan_timeout
        self.connect_timeout = connect_timeout
        self.reconnect_delay = reconnect_delay

        self._dec = p.Decoder()
        self._seq = 0
        self._sent = 0
        self._dropped = 0
        self._connects = 0
        self.lift = None
        self.imu = None

        self._inbox = bytearray()
        self._inbox_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._last_vel = 0.0
        self._last_ping = 0.0
        self._throttled = 0

        self._client = None
        self._connected = threading.Event()
        self._closing = threading.Event()
        self._last_error = ""
        # 串行写队列：最新速度帧覆盖旧速度帧（避免积压延迟），模式/急停/升降保序发送
        self._tx_lock = threading.Lock()
        self._tx_vel: bytes | None = None
        self._tx_ctrl: list[bytes] = []
        self._tx_wakeup: asyncio.Event | None = None
        self._tx_fail_streak = 0

        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, name="ble", daemon=True)
        self._thread.start()
        self._submit(self._supervise())
        self._submit(self._tx_worker())

        # 等第一次连上再返回，连不上就把原因说清楚。
        # 时间是「扫描 + 连接」两段之和，留点余量。
        if not self._connected.wait(timeout=scan_timeout + connect_timeout + 5.0):
            reason = self._last_error or "超时"
            self.close()
            raise RuntimeError(f"连不上 BLE 设备（{reason}）")

    # -- 后台事件循环 ---------------------------------------------------
    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _submit(self, coro):
        return asyncio.run_coroutine_threadsafe(coro, self._loop)

    async def _resolve_device(self):
        """返回一个 BLEDevice。**必须先扫一遍**。

        Windows 上直接 BleakClient("48:87:...") 经常报 "device not found"：
        WinRT 的 FromBluetoothAddressAsync 只认系统缓存里的设备。先用
        find_device_by_address 扫一次，把设备对象拿到手再连就稳了。
        """
        from bleak import BleakScanner

        if self.address:
            dev = await BleakScanner.find_device_by_address(self.address, timeout=self.scan_timeout)
            if dev is not None:
                return dev
            if not self._scan_allowed:
                raise RuntimeError(f"扫不到地址 {self.address}")
            # 地址变了（换了模块）就退回按名字扫
            self.address = None

        found = await BleakScanner.discover(timeout=self.scan_timeout, return_adv=True)
        best = None
        for dev, adv in found.values():
            dev_name = (dev.name or "").upper()
            if dev_name == self.name.upper() or self.name.upper() in dev_name:
                rssi = adv.rssi if adv else -999
                if best is None or rssi > best[1]:
                    best = (dev, rssi)
        if best is None:
            raise RuntimeError(f"没扫到名字含 {self.name!r} 的设备")
        self.address = best[0].address
        return best[0]

    async def _supervise(self) -> None:
        """连接 → 保持 → 断了重连，直到 close()。"""
        from bleak import BleakClient

        while not self._closing.is_set():
            try:
                device = await self._resolve_device()

                def on_disconnect(_client) -> None:
                    self._connected.clear()

                client = BleakClient(device, disconnected_callback=on_disconnect, timeout=self.connect_timeout)
                await client.connect()
                await client.start_notify(self.char_uuid, self._on_notify)
                self._client = client
                self._connects += 1
                self._last_error = ""
                self._connected.set()
            except Exception as exc:  # noqa: BLE001
                self._last_error = f"{type(exc).__name__}: {exc}"
                self._client = None
                self._connected.clear()
                # 直连默认 MAC 失败，下一轮改成扫描找名字
                if self._scan_allowed and self.address == DEFAULT_ADDRESS:
                    self.address = None
                await asyncio.sleep(self.reconnect_delay)
                continue

            # 连接保持期间在这里空转，断线回调会清掉 _connected
            while not self._closing.is_set() and self._connected.is_set():
                await asyncio.sleep(0.2)
            self._client = None
            if not self._closing.is_set():
                await asyncio.sleep(self.reconnect_delay)

    def _on_notify(self, _char, data: bytearray) -> None:
        with self._inbox_lock:
            self._inbox.extend(data)

    # -- 发送 -----------------------------------------------------------
    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _signal_tx(self) -> None:
        ev = self._tx_wakeup
        if ev is not None and not self._loop.is_closed():
            try:
                self._loop.call_soon_threadsafe(ev.set)
            except Exception:  # noqa: BLE001
                pass

    async def _tx_worker(self) -> None:
        """单协程串行写 GATT：避免并发堆积把 WinRT BLE 写通道打死。"""
        self._tx_wakeup = asyncio.Event()
        while not self._closing.is_set():
            frame: bytes | None = None
            with self._tx_lock:
                if self._tx_ctrl:
                    frame = self._tx_ctrl.pop(0)
                elif self._tx_vel is not None:
                    frame = self._tx_vel
                    self._tx_vel = None
            if frame is None:
                self._tx_wakeup.clear()
                try:
                    await asyncio.wait_for(self._tx_wakeup.wait(), timeout=0.2)
                except asyncio.TimeoutError:
                    pass
                continue
            client = self._client
            if client is None or not self._connected.is_set():
                self._dropped += 1
                continue
            try:
                await asyncio.wait_for(
                    client.write_gatt_char(self.char_uuid, frame, response=False),
                    timeout=1.0,
                )
                self._sent += 1
                self._tx_fail_streak = 0
            except Exception as exc:  # noqa: BLE001
                self._dropped += 1
                self._tx_fail_streak += 1
                self._last_error = f"BLE写入失败: {type(exc).__name__}: {exc}"
                if self._tx_fail_streak >= 8:
                    # 连续写死说明 WinRT GATT 通道僵死，主动触发重连恢复
                    self._tx_fail_streak = 0
                    self._connected.clear()
                    try:
                        await asyncio.wait_for(client.disconnect(), timeout=2.0)
                    except Exception:  # noqa: BLE001
                        pass

    def _write(self, builder, *, coalesce_vel: bool = False) -> None:
        """把一帧放进串行发送队列并立刻返回，绝不阻塞控制回路。"""
        client = self._client
        if client is None or not self._connected.is_set():
            self._dropped += 1
            return
        with self._write_lock:
            frame = builder(self._next_seq())
        with self._tx_lock:
            if coalesce_vel:
                self._tx_vel = frame
            else:
                if len(self._tx_ctrl) >= 32:
                    self._tx_ctrl.pop(0)
                    self._dropped += 1
                self._tx_ctrl.append(frame)
        self._signal_tx()

    def send_vel(self, v: float, w: float) -> None:
        now = time.monotonic()
        if now - self._last_vel < 1.0 / self.MAX_VEL_HZ:
            self._throttled += 1
            return
        self._last_vel = now
        self._write(lambda s: p.encode_vel_mm(v * 1000.0, w, s), coalesce_vel=True)

    def send_mode(self, mode: int) -> None:
        self._write(lambda s: p.encode_mode(mode, s))

    def send_ping(self) -> None:
        now = time.monotonic()
        if now - self._last_ping < 1.0 / self.MAX_PING_HZ:
            self._throttled += 1
            return
        self._last_ping = now
        self._write(p.encode_ping)

    def send_raw(self, builder) -> None:
        self._write(builder)

    def estop(self) -> None:
        self._write(p.encode_estop)

    # -- 接收 -----------------------------------------------------------
    def poll(self) -> list[p.State]:
        with self._inbox_lock:
            if not self._inbox:
                return []
            data = bytes(self._inbox)
            self._inbox.clear()

        states: list[p.State] = []
        for cmd, payload in self._dec.feed(data):
            if cmd == p.FB_STATE:
                st = p.parse_state(payload)
                if st is not None:
                    states.append(st)
            elif cmd == p.FB_LIFT_STATE:
                lift = p.parse_lift_state(payload)
                if lift is not None:
                    self.lift = lift
            elif cmd == p.FB_IMU:
                # 手机 App 插在同一条 TCP 流里的 IMU 遥测，不是 MCU 发的
                imu = p.parse_imu(payload)
                if imu is not None:
                    self.imu = imu
        return states

    # -- 状态 -----------------------------------------------------------
    @property
    def is_connected(self) -> bool:
        return self._connected.is_set()

    @property
    def stats(self) -> dict:
        return {
            "frames": self._dec.frames,
            "crc_errors": self._dec.crc_errors,
            "sent": self._sent,
            "dropped": self._dropped,
            "throttled": self._throttled,
            "connects": self._connects,
            "connected": self.is_connected,
            "address": self.address,
            "last_error": self._last_error,
        }

    def close(self) -> None:
        self._closing.set()
        client = self._client
        if client is not None:
            try:
                self._submit(client.disconnect()).result(timeout=3)
            except Exception:  # noqa: BLE001
                pass
        self._connected.clear()
        try:
            self._loop.call_soon_threadsafe(self._loop.stop)
        except Exception:  # noqa: BLE001
            pass
        self._thread.join(timeout=2.0)


def open_ble(port: str | None = None) -> BleLink:
    """从 --port 的写法决定连哪个设备。

        ble / bt24 / bluetooth      → 按默认名字扫
        48:87:2D:D0:AC:A1           → 直接连这个地址
        ble:48:87:2D:D0:AC:A1       → 同上
    """
    text = (port or "").strip()
    for prefix in ("ble:", "bt:", "bt24:"):
        if text.lower().startswith(prefix):
            text = text[len(prefix):]
            break

    if _MAC_RE.match(text):
        return BleLink(address=text)
    return BleLink()
