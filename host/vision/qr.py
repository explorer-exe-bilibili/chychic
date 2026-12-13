"""启动二维码识别与任务解析。

二维码内容形如 ``123+123``：

  第一段 3 位 = 抓取顺序的颜色   1=绿色  2=深蓝色  3=浅蓝色
  第二段 3 位 = 对应物料放置的圆环号

⚠️ **规则手册里的例子和文字描述对不上**，必须去「规则答疑中心」确认：

  手册原文：「123+123 意为在 B 区先抓取绿色、再深蓝、再浅蓝；在 C 区把绿色
  放 3 号圆环、深蓝放 2 号圆环、浅蓝放 1 号圆环。」

  按位置对应应该是 绿→1、深蓝→2、浅蓝→3，但文字写的是反过来的。
  所以这里做成可配置项 ``RING_ORDER``，默认按**文字描述**（倒序），
  拿到官方答复后改一个常量即可，不影响其他代码。
"""

from __future__ import annotations

import re
import time
from dataclasses import dataclass, field

import numpy as np

COLOR_MAP = {"1": "green", "2": "darkblue", "3": "lightblue"}
COLOR_CN = {"green": "绿色", "darkblue": "深蓝色", "lightblue": "浅蓝色"}

# "reversed" = 按手册文字描述（第二段从后往前对应）
# "direct"   = 按位置对应
RING_ORDER = "reversed"

#: 单次 read() 花在「预处理变体」上的时间预算（毫秒）。
#: 控在 40ms 内避免手机端空画面持续烧 CPU；需要远距放大时在便宜变体之后兜底。
QR_BUDGET_MS = 40.0

#: 变体统一在这么宽的工作图上跑。1280x720 缩到 960x540，后面的 2 倍放大
#: 也才 1920x1080，手机（cv2 4.5.4）扛得住。
QR_WORK_WIDTH = 960

#: 放大变体的像素总量上限。1920x1080 = 2.07M 放行，2560x1440 = 3.69M 拒绝
#: （1280x720 直接 2 倍放大就是这个量级，太慢）。
QR_MAX_UPSCALE_PIXELS = 2_200_000

#: 透视矫正后正方形的边长范围（像素）：太小没信息，太大白花时间。
QR_QUAD_MIN_SIDE = 80
QR_QUAD_MAX_SIDE = 512


@dataclass
class Task:
    """二维码解析结果。"""

    raw: str = ""
    colors: list[str] = field(default_factory=list)   # 抓取顺序
    rings: list[int] = field(default_factory=list)    # 放置环号

    def __str__(self) -> str:
        return f"Task({self.raw!r} colors={self.colors} rings={self.rings})"


def parse_task(text: str) -> Task | None:
    """把二维码字符串解析成 Task。解析不了返回 None，调用方继续扫。"""
    text = (text or "").strip()
    if not text:
        return None

    groups = re.findall(r"[1-3]{3}", text)
    if len(groups) < 2:
        return None

    color_part, ring_part = groups[0], groups[1]
    colors = [COLOR_MAP.get(ch, "?") for ch in color_part]
    rings = [int(ch) for ch in ring_part]
    if "?" in colors:
        return None
    if RING_ORDER == "reversed":
        rings = list(reversed(rings))

    return Task(raw=text, colors=colors, rings=rings)


class QRReader:
    """OpenCV 自带 QRCodeDetector，不依赖 pyzbar（arm64 上装 zbar 挺麻烦）。

    OpenCV 4.5 的 QRCodeDetector 对**手机屏幕上的码**很挑：屏幕又亮又反光，
    相机拍下来还有摩尔纹、透视和轻微失焦，经常出现「四边形定位到了、内容
    解不出」的情况。所以这里做成一条**从便宜到贵**的变体链：

    1. `raw`   原图直接 detectAndDecode（和旧版完全一致，保证没有退步）；
    2. `warp`  已经定位到四边形却解不出时，透视矫正成正方形再放大 2 倍；
    3. 预处理链，统一先把工作图缩到 960 宽：

       `up2x`      2 倍放大（像素总量超上限就跳过）
       `blur3`     3x3 高斯模糊（去摩尔纹/噪声）
       `otsu`      Otsu 全局二值化
       `ada31_5`   自适应阈值 blockSize=31 C=5
       `ada51_5`   自适应阈值 blockSize=51 C=5
       `ada31_10`  自适应阈值 blockSize=31 C=10
       `ada51_10`  自适应阈值 blockSize=51 C=10
       `inv`       反色（白底黑码、屏幕负片）
       `multi`     detectAndDecodeMulti，取第一个非空
       `wechat`    只有装了 opencv-contrib 才有，始终可选、绝不依赖

    时间预算 `budget_ms`：每开始一个变体之前看一眼表，超了就停手，
    宁可这一帧放弃也不把视觉线程卡住。
    """

    def __init__(self, downscale: float = 1.0, budget_ms: float = QR_BUDGET_MS) -> None:
        """初始化检测器。

        参数：
            downscale：先把输入帧按这个比例缩放（1.0 = 不缩放），沿用旧参数。
            budget_ms：单次 read() 最多在变体上花多少毫秒。
        返回：
            None。
        """
        import cv2

        self._cv2 = cv2
        self._det = cv2.QRCodeDetector()
        self._scale = downscale
        self.budget_ms = float(budget_ms)
        #: 上一次 read() 成功的变体名（"raw"/"up2x"/...），失败为 None。
        #: 只给测试和日志看，不参与业务逻辑。
        self.last_variant: str | None = None
        self._has_multi = hasattr(self._det, "detectAndDecodeMulti")
        #: wechat_qrcode 检测器；None = 还没建，False = 确认用不了、别再试。
        self._wechat = None

    # -- 单张图的解码 ---------------------------------------------------
    def _decode(self, img) -> str | None:
        """对一张图跑一次 detectAndDecode。

        参数：
            img：待解码图（BGR 或单通道灰度）。
        返回：
            非空字符串；没解出或 OpenCV 抛错都返回 None。
        """
        try:
            text, _pts, _ = self._det.detectAndDecode(img)
        except self._cv2.error:
            return None
        return text or None

    def _decode_and_locate(self, img) -> tuple[str | None, np.ndarray | None]:
        """跑一次 detectAndDecode，顺带把定位到的四边形带出来。

        参数：
            img：待解码图。
        返回：
            (text, quad)：text 非空表示解出；quad 是 (4, 2) float32 角点，
            没定位到码时为 None。定位到了但解不出时 text 为 None、quad 有值，
            后面可以拿它做透视矫正。
        """
        try:
            text, pts, _ = self._det.detectAndDecode(img)
        except self._cv2.error:
            return None, None
        quad = None
        if pts is not None:
            try:
                quad = np.asarray(pts, dtype=np.float32).reshape(4, 2)
            except (TypeError, ValueError):
                quad = None
        return (text or None), quad

    def _decode_quad(self, img, quad: np.ndarray) -> str | None:
        """把定位到的四边形透视矫正成正方形再解一次。

        手机屏常常是斜着、带透视的，原图上直接采样会解错；先把四个角拉成
        正视图、再放大一倍，采样的像素就够密了。

        参数：
            img：原图（BGR）。
            quad：(4, 2) 的角点，左上/右上/右下/左下。
        返回：
            解出的字符串；解不出返回 None。
        """
        cv2 = self._cv2
        side_w = max(float(np.linalg.norm(quad[0] - quad[1])),
                     float(np.linalg.norm(quad[2] - quad[3])))
        side_h = max(float(np.linalg.norm(quad[0] - quad[3])),
                     float(np.linalg.norm(quad[1] - quad[2])))
        if side_w < 8.0 or side_h < 8.0:
            return None  # 定位到的框太小，硬矫正只会放出一堆马赛克

        # 边长放大 2 倍再采样，上限 512 是为了控住解码耗时
        side = int(max(QR_QUAD_MIN_SIDE, min(QR_QUAD_MAX_SIDE, max(side_w, side_h) * 2.0)))
        dst = np.float32([[0, 0], [side - 1, 0], [side - 1, side - 1], [0, side - 1]])
        try:
            matrix = cv2.getPerspectiveTransform(quad, dst)
            square = cv2.warpPerspective(img, matrix, (side, side), flags=cv2.INTER_CUBIC)
        except cv2.error:
            return None

        gray = cv2.cvtColor(square, cv2.COLOR_BGR2GRAY)
        otsu = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
        for candidate in (square, otsu):
            text = self._decode(candidate)
            if text:
                return text
        return None

    # -- 变体 -----------------------------------------------------------
    def _work_image(self, img: np.ndarray) -> np.ndarray:
        """变体统一在这张工作图上跑：宽超过 QR_WORK_WIDTH 就按比例缩小。

        参数：
            img：原图（BGR）。
        返回：
            宽 <= QR_WORK_WIDTH 的 BGR 图（本来就够小则原样返回，不复制）。
        """
        cv2 = self._cv2
        height, width = img.shape[:2]
        if width <= QR_WORK_WIDTH or width <= 0:
            return img
        new_h = max(1, int(round(height * QR_WORK_WIDTH / float(width))))
        return cv2.resize(img, (QR_WORK_WIDTH, new_h), interpolation=cv2.INTER_AREA)

    def _variants(self):
        """按成本从低到高列出预处理变体。

        返回：
            [(变体名, 生成函数), ...]；生成函数收 (work, gray) 返回待解码图，
            当前条件下不划算时返回 None（例如放大后像素超上限）。
        """
        cv2 = self._cv2

        def up2x(work, _gray):
            height, width = work.shape[:2]
            if width * height * 4 > QR_MAX_UPSCALE_PIXELS:
                return None  # 放完太大，解码会拖垮这一帧
            return cv2.resize(work, (width * 2, height * 2), interpolation=cv2.INTER_CUBIC)

        def blur3(work, _gray):
            return cv2.GaussianBlur(work, (3, 3), 0)

        def otsu(_work, gray):
            return cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]

        def adaptive(block: int, c: int):
            def make(_work, gray):
                return cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                             cv2.THRESH_BINARY, block, c)
            return make

        def invert(_work, gray):
            return cv2.bitwise_not(gray)

        # 先跑轻量的滤波与二值化变体，最后才用最耗时的 2x 放大（1080p）兜底，
        # 避免画面无二维码时每帧都被 1080p INTER_CUBIC + QRCodeDetector 拉高负载。
        return [
            ("blur3", blur3),
            ("otsu", otsu),
            ("ada31_5", adaptive(31, 5)),
            ("ada51_5", adaptive(51, 5)),
            ("ada31_10", adaptive(31, 10)),
            ("ada51_10", adaptive(51, 10)),
            ("inv", invert),
            ("up2x", up2x),
        ]

    def _decode_multi(self, gray: np.ndarray) -> str | None:
        """detectAndDecodeMulti：画面里有好几张码时取第一张非空的。

        参数：
            gray：单通道工作图。
        返回：
            解出的字符串；解不出或这版 OpenCV 没有该接口返回 None。
        """
        if not self._has_multi:
            return None
        try:
            found, texts, _pts, _ = self._det.detectAndDecodeMulti(gray)
        except self._cv2.error:
            return None
        if not found:
            return None
        for item in texts:
            if item:
                return str(item)
        return None

    def _decode_wechat(self, work: np.ndarray) -> str | None:
        """可选兜底：装了 opencv-contrib 的 wechat_qrcode 就再用它解一次。

        手机上是纯 opencv（没有 wechat_qrcode），所以这里**永远只是可选**：
        模块不存在、模型文件缺失、构造或解码抛异常，都返回 None 并永久关闭，
        之后不再尝试。

        参数：
            work：工作图（BGR）。
        返回：
            解出的字符串；不可用或没解出返回 None。
        """
        cv2 = self._cv2
        if self._wechat is False:
            return None
        if self._wechat is None:
            try:
                factory = getattr(cv2, "wechat_qrcode_WeChatQRCode", None)
                self._wechat = factory() if factory is not None else False
            except Exception:  # noqa: BLE001 - 模型文件缺失等，退化成「没有」
                self._wechat = False
            if self._wechat is False:
                return None
        try:
            result = self._wechat.detectAndDecode(work)
        except Exception:  # noqa: BLE001 - 这版实现崩了就永久关掉
            self._wechat = False
            return None
        # WeChatQRCode.detectAndDecode 返回 (文字列表, 角点列表)
        decoded = result[0] if isinstance(result, tuple) and result else result
        for item in decoded or ():
            if item:
                return str(item)
        return None

    # -- 对外接口 -------------------------------------------------------
    def read(self, frame_bgr) -> str | None:
        """从一帧 BGR 图里读二维码内容。

        参数：
            frame_bgr：相机帧，np.ndarray，形状 HxWx3，BGR 通道顺序。
        返回：
            解出的非空字符串；这一帧没解出返回 None。
        副作用：
            self.last_variant 记录成功的那一步（失败为 None），仅供测试/日志。
        """
        cv2 = self._cv2
        self.last_variant = None
        if frame_bgr is None or getattr(frame_bgr, "size", 0) == 0:
            return None

        img = frame_bgr
        if self._scale != 1.0:
            img = cv2.resize(img, None, fx=self._scale, fy=self._scale)

        deadline = time.monotonic() + self.budget_ms / 1000.0

        # 1) 原图：和旧版一模一样，先保证没有退步
        text, quad = self._decode_and_locate(img)
        if text:
            self.last_variant = "raw"
            return text

        # 2) 定位到框却解不出：多半是透视/太小，矫正后放大再解
        if quad is not None:
            text = self._decode_quad(img, quad)
            if text:
                self.last_variant = "warp"
                return text

        # 3) 预处理变体链，统一在 960 宽的工作图上跑
        work = self._work_image(img)
        gray = cv2.cvtColor(work, cv2.COLOR_BGR2GRAY)
        for name, make in self._variants():
            if time.monotonic() >= deadline:
                break  # 超预算就停手，别把视觉线程卡住
            try:
                candidate = make(work, gray)
            except cv2.error:
                continue
            if candidate is None:
                continue
            text = self._decode(candidate)
            if text:
                self.last_variant = name
                return text

        # 4) 多码接口 / wechat 兜底
        if time.monotonic() < deadline:
            text = self._decode_multi(gray)
            if text:
                self.last_variant = "multi"
                return text
        text = self._decode_wechat(work)
        if text:
            self.last_variant = "wechat"
            return text
        return None
