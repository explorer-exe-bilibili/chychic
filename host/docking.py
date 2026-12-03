"""进叉/放置时的对准控制器。

为什么单独一层
    循迹盯的是一条线，对准盯的是三个已知间距的特征点，调参互相干扰。
    混在一起的话，改对准参数会把循迹带坏。

差速车不能横移，那怎么对准
    只能「边前进边修正」：横向误差随前进距离衰减，最后一段靠已经摆正的
    航向直插进去。所以分三段：

        远段  pursuit  两个信号都用，增益大
        近段  settle   降速，增益收一半
        贴脸  straight 直进最后一段，不再纠偏

    最后一段必须直进：距离 100mm 时 10mm 的横向误差在画面里非常显眼，
    再用大增益去怼，车会左右摆，反而对不准。

三个特征点为什么能分开「横移」和「转头」
    设三个点在车体坐标系里横向位置 X_i、距离 Z_i，小角度下画面偏移约

        u_i ≈ f · (X_i + d) / Z_i − f · ψ

    d 是横向偏移、ψ 是航向偏差。注意两项的形状完全不同：

    · 旋转项 −f·ψ 对三个点是**同一个值**，所以中间减两边的平均会把它消掉
    · 平移项 +f·d/Z_i 因为 Z_i 不同而大小不同（中间的点最近、Z 最小，
      偏得最多），所以它在「中间减两边」里留了下来

    于是：

        skew = mid − (left + right)/2   →  只反映横向偏差 d
        mean = (left + mid + right)/3   →  横向和航向的混合

    只盯中间那个是不行的：车歪了的时候中间那个照样可能落在画面正中。
    必须至少看到左右两个，才能把两种偏差分开。
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class DockConfig:
    """对准参数。上赛道先调 target / k_lat / k_head / tol_skew 这几个。"""

    #: 对准的参考点：叉子缺口在画面里的归一化横向位置（-1 最左、+1 最右）。
    #: 相机和叉子都固定在车身上，所以这个值是常数，标一次就够。
    #: 相机装在桅杆顶上、居中安装的话就是 0，接近画面中线。
    target: float = 0.0
    v_far: float = 0.18  # 远段速度 m/s
    v_near: float = 0.09  # 近段速度
    v_final: float = 0.07  # 贴脸直进速度
    k_lat: float = 1.4  # 横向偏差(skew)的转向增益，最敏感的一个
    k_head: float = 0.9  # 航向偏差(mean)的转向增益
    w_max: float = 0.9  # 角速度限幅 rad/s
    near_frac: float = 0.55  # 目标下沿超过画面高度这个比例算「近了」
    fine_frac: float = 0.72  # 再超过这个就锁航向直进
    tol_skew: float = 0.015  # 横向偏差达标线（归一化），约等于 10mm
    tol_mean: float = 0.03  # 航向偏差达标线
    near_gain: float = 0.5  # 近段把增益收一半，避免贴脸时来回摆


@dataclass
class DockOutput:
    v: float
    w: float
    phase: str  # "far" / "near" / "final"
    mean: float
    skew: float
    aligned: bool


class DockController:
    """把画面里三个特征的横向位置变成速度指令。"""

    def __init__(self, cfg: DockConfig | None = None) -> None:
        self.cfg = cfg or DockConfig()

    def reset(self) -> None:
        """换一个进叉目标时清状态。"""

    @staticmethod
    def estimate(offsets: list[float]) -> tuple[float, float]:
        """返回 (mean, skew)。

        offsets: 三个特征的归一化横向偏移，必须按**左、中、右**排好。
                 -1 最左、+1 最右、0 画面正中。
        mean:    三点整体偏移，横向 + 航向的混合
        skew:    中间相对两边的偏移，只反映横向（旋转那部分被减掉了）
        """
        if len(offsets) != 3:
            raise ValueError(f"需要三个特征点，拿到 {len(offsets)} 个")
        left, mid, right = offsets
        mean = (left + mid + right) / 3.0
        skew = mid - (left + right) / 2.0
        return mean, skew

    def update(self, offsets: list[float], nearness: float) -> DockOutput:
        """offsets 为三个特征的横向偏移，nearness 为目标下沿 / 画面高度。

        参考点不是画面中线，而是 cfg.target（叉子缺口在画面里的位置）：
        相机和叉子都固定在车身上，所以「目标压在缺口正上方」才是对准，
        而不是「目标落在画面正中」。
        """
        cfg = self.cfg
        mean, skew = self.estimate(offsets)
        # 平移偏差：三点整体相对缺口偏了多少。skew 里不含这个分量，不用改。
        mean = mean - cfg.target

        if nearness >= cfg.fine_frac:
            phase = "final"
        elif nearness >= cfg.near_frac:
            phase = "near"
        else:
            phase = "far"

        if phase == "final":
            # 已经贴脸：只走直线，靠前面摆正的航向吃最后一段
            return DockOutput(cfg.v_final, 0.0, phase, mean, skew, self._aligned(mean, skew))

        gain = 1.0 if phase == "far" else cfg.near_gain
        w = -gain * (cfg.k_lat * skew + cfg.k_head * mean)
        w = max(-cfg.w_max, min(cfg.w_max, w))

        v = cfg.v_far if phase == "far" else cfg.v_near
        # 偏得越多开得越慢，给自己留修正时间
        error = max(abs(skew) * 6.0, abs(mean) * 3.0)
        v *= 1.0 - 0.6 * min(1.0, error)
        return DockOutput(v, w, phase, mean, skew, self._aligned(mean, skew))

    def _aligned(self, mean: float, skew: float) -> bool:
        return abs(skew) <= self.cfg.tol_skew and abs(mean) <= self.cfg.tol_mean

    @staticmethod
    def pick_three(offsets: list[float]) -> list[float] | None:
        """从若干检出里挑出最左、最接近中线、最右的三个，排好序返回。

        少于三个返回 None，调用方应该继续往前跑近一点再试。
        """
        if len(offsets) < 3:
            return None
        ordered = sorted(offsets)
        middle = min(ordered, key=abs)
        return [ordered[0], middle, ordered[-1]]
