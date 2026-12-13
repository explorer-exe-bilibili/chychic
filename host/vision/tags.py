"""AprilTag 检测（cv2.aruco，不依赖额外的 apriltag 库）。

为什么用 aruco：OpenCV 自带，手机 chroot 里不用 apt 装东西，和现有的
QRCodeDetector / Hough 圆环一套依赖。

字典族：规则手册给的生成器（chaitanyantr.github.io/apriltag.html）默认是
**tag36h11**，所以默认用 ``DICT_APRILTAG_36h11``。要换族改 ``TAG_FAMILY``
一个常量即可，同一个检测器里不同族的 tag 不会互相误认。

测距：tag 的边长是印出来的、已知的（``tag_mm``），所以

    Z = fx × tag_mm / size_px

fx 来自相机标定（``vision/distance.py``），``size`` 是外接正方形四边的
平均像素长度。比用物料宽度测距稳得多：tag 是平面的、边缘锐利，不存在
「圆柱侧面被拉伸」的问题。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

#: 默认字典族。组委会的生成器默认 tag36h11。
TAG_FAMILY = "DICT_APRILTAG_36h11"


@dataclass(frozen=True)
class Tag:
    """一个检测到的 tag。长度单位都是像素。"""

    tag_id: int  # tag 的编号（生成器里显示的那个数字）
    cx: float  # 中心横坐标
    cy: float  # 中心纵坐标
    size: float  # 四边平均边长，测距用它
    corners: tuple  # 四个角点 ((x,y), ...) 顺时针

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移：-1 最左、0 正中、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        return (f"tag{self.tag_id} off={self.offset(frame_width):+.2f} "
                f"size={self.size:.0f}px")


class TagDetector:
    """把画面里的 AprilTag 找出来。

    参数
    ----
    family       : 字典族名字，见 ``TAG_FAMILY``
    min_size_frac: 小于画面高度这个比例的 tag 直接丢掉（远处的噪点/反光）
    """

    def __init__(self, family: str = TAG_FAMILY, min_size_frac: float = 0.008) -> None:
        import cv2

        self._cv2 = cv2
        self.min_size_frac = min_size_frac
        aruco = cv2.aruco
        code = getattr(aruco, family, None)
        if code is None:  # 拼错或这版 OpenCV 没这个族，退回 36h11
            code = aruco.DICT_APRILTAG_36h11
        self._dict = aruco.getPredefinedDictionary(code)

        # 车在动，tag 会糊、会斜：阈值窗口放宽一点，角点做亚像素精修
        # OpenCV 4.5 只有 DetectorParameters_create()；4.7+ 才有 DetectorParameters()。
        if hasattr(aruco, "DetectorParameters"):
            params = aruco.DetectorParameters()
        else:
            params = aruco.DetectorParameters_create()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        params.adaptiveThreshWinSizeMin = 5
        params.adaptiveThreshWinSizeMax = 23
        self._params = params

        # OpenCV ≥4.7 的新接口；老版本用 detectMarkers(img, dict, params)
        self._det = aruco.ArucoDetector(self._dict, params) if hasattr(aruco, "ArucoDetector") else None

    def detect(self, frame_bgr) -> list[Tag]:
        """返回画面里的所有 tag，按面积从大到小。"""
        cv2 = self._cv2
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        if self._det is not None:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)

        if ids is None or len(ids) == 0:
            return []

        h = frame_bgr.shape[0]
        min_size = max(4.0, h * self.min_size_frac)
        found: list[Tag] = []
        for pts, tid in zip(corners, ids.reshape(-1)):
            quad = np.asarray(pts, dtype=np.float64).reshape(4, 2)
            # 四边平均长度：斜着看也是同一个数，比外接框稳定
            edges = [np.linalg.norm(quad[i] - quad[(i + 1) % 4]) for i in range(4)]
            size = float(sum(edges) / 4.0)
            if size < min_size:
                continue
            found.append(
                Tag(
                    tag_id=int(tid),
                    cx=float(quad[:, 0].mean()),
                    cy=float(quad[:, 1].mean()),
                    size=size,
                    corners=tuple((float(x), float(y)) for x, y in quad),
                )
            )
        found.sort(key=lambda t: t.size, reverse=True)
        return found


def draw(frame, tags: list[Tag]):
    """在画面上画出检测到的 tag（调试/网页预览用）。空列表直接返回原图，有目标时返回副本不改原图。"""
    if not tags:
        return frame
    import cv2

    out = frame.copy()
    for tag in tags:
        pts = np.asarray(tag.corners, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(out, [pts], True, (0, 220, 255), 2)
        x, y = int(tag.cx), int(tag.cy)
        cv2.putText(out, f"tag{tag.tag_id}", (x - 24, y + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(out, f"tag{tag.tag_id}", (x - 24, y + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
    return out
