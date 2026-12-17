"""灯效识别与五靶状态分类（M3.2 / 中期考核第 ① 题）——纯 Python，无 ROS 依赖。

算法（传统 CV，按任务书 §2.4 M3.2 基础档）：

1. RGB→HSV，按 ``side`` 取颜色区间抠出亮灯条 mask（蓝方一段、红方两段）；
2. 形态学去噪 + 连通域（面积 / 长宽比过滤）得到「灯条」；
3. 按像素距离聚类：同一靶的灯条聚成一簇（``cluster_distance``）；
   * 一簇 ≥ ``pending_min_bars`` 条 → 待激活靶候选（pending 靶 4 条全亮）；
   * 一簇 == 2 条 → 已激活靶候选（active 靶仅 2 条切向亮）；
4. 取 pending 簇中心像素，用 :meth:`VisionGeometry.backproject_to_rune_plane`
   反投影到靶面平面（法向已知的平面求交，无需 PnP），``theta_of_point`` 得极角 θ_p；
5. 由 θ_p 按 72° 等角生成 5 个槽位角，``target_center`` + ``project`` 得到槽位像素中心与深度；
6. 每个槽位取靶板内切圆 ROI（半径 = fx·plate_size/2/depth），统计 mask 亮像元比例：
   pending 槽位 = PENDING；亮比 ≥ active 阈 = ACTIVE；否则 OFF；
7. :class:`DetectionTracker` 做时间去抖：pending 连续 ``debounce_frames`` 帧一致才有效，
   丢失不超过 ``max_lost_frames`` 帧仍保持（coasting），输出 0..1 confidence。

槽位编号约定：本模块不依赖仿真真值（拿不到 hub 绝对角），因此把 **pending 靶定义为
槽位 0**，其余槽位按 θ_p + k·72° 递增（从上方看逆时针）。槽位编号在 pending 切换时
按 72° 循环移位做连续性映射，``states/theta/slot_centers`` 始终自洽。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from ..common.geometry import TARGET_COUNT, TARGET_STEP, VisionGeometry, wrap_pi

__all__ = [
    "TARGET_OFF",
    "TARGET_PENDING",
    "TARGET_ACTIVE",
    "Bar",
    "BarCluster",
    "DetectorParams",
    "SlotObservation",
    "FrameDetection",
    "TrackedDetection",
    "RuneDetector",
    "DetectionTracker",
    "hsv_mask",
    "find_bars",
    "cluster_bars",
    "rotate_states",
    "nan_tuple",
]

#: 灯态（与 RuneDetection.states / 仿真 target_states 一致）
TARGET_OFF = 0
TARGET_PENDING = 1
TARGET_ACTIVE = 2

_NAN = float("nan")


def nan_tuple() -> Tuple[float, float]:
    return (_NAN, _NAN)


# ---------------------------------------------------------------------------
# 参数
# ---------------------------------------------------------------------------
@dataclass
class DetectorParams:
    """检测参数（全部来自 ``config/sim.yaml`` 的 ``detector_node`` 段，禁止业务代码硬编码）。"""

    side: str = "blue"

    # ---- 灯条 HSV 阈值（OpenCV H∈[0,180]）----
    hsv_lower_blue: Tuple[int, int, int] = (95, 170, 170)
    hsv_upper_blue: Tuple[int, int, int] = (112, 255, 255)
    hsv_lower_red: Tuple[int, int, int] = (0, 170, 170)
    hsv_upper_red: Tuple[int, int, int] = (10, 255, 255)
    hsv_lower_red2: Tuple[int, int, int] = (170, 170, 170)
    hsv_upper_red2: Tuple[int, int, int] = (180, 255, 255)

    # ---- 灯条连通域过滤 ----
    bar_area_min: int = 25
    bar_area_max: int = 20000
    bar_min_side: float = 2.5     # 最小边长 px（过滤噪点/细线）
    bar_max_side: float = 120.0   # 最大边长 px（过滤场地长线条）
    bar_max_aspect: float = 8.0   # 长宽比上限（灯条近似矩形）
    morph_kernel: int = 3

    # ---- 聚类与候选判定 ----
    cluster_distance: float = 100.0
    pending_min_bars: int = 3
    active_min_bars: int = 2

    # ---- 槽位 ROI 亮比阈值（靶板内切圆内 mask 亮像元比例）----
    slot_lit_ratio_pending: float = 0.070
    slot_lit_ratio_active: float = 0.022
    roi_radius_scale: float = 1.0
    #: 反投影点必须落在「靶心圆环」上的容差（m）；滤除场地线条等非靶面亮块
    target_radius_tolerance: float = 0.10

    # ---- 性能 ----
    detect_scale: float = 1.0     # <1 时先下采样再检测（坐标会换算回全分辨率）

    # ---- 时间去抖 ----
    debounce_frames: int = 3
    max_lost_frames: int = 15
    state_debounce_frames: int = 3
    coast_confidence_decay: float = 0.55

    def hsv_ranges(self) -> List[Tuple[np.ndarray, np.ndarray]]:
        """按 side 返回 HSV 区间列表（红方跨越 H=0/180，需要两段）。"""
        if self.side == "red":
            return [
                (np.array(self.hsv_lower_red, dtype=np.uint8), np.array(self.hsv_upper_red, dtype=np.uint8)),
                (np.array(self.hsv_lower_red2, dtype=np.uint8), np.array(self.hsv_upper_red2, dtype=np.uint8)),
            ]
        return [
            (np.array(self.hsv_lower_blue, dtype=np.uint8), np.array(self.hsv_upper_blue, dtype=np.uint8)),
        ]


# ---------------------------------------------------------------------------
# 基础数据类型
# ---------------------------------------------------------------------------
@dataclass
class Bar:
    """一根灯条（连通域）在**全分辨率**图像中的属性。"""

    u: float
    v: float
    area: float
    width: float
    height: float
    angle: float  # minAreaRect 角度（deg）


@dataclass
class BarCluster:
    """距离聚类后的一簇灯条（= 某个靶的灯条集合，可能含相邻靶误聚）。"""

    bars: List[Bar] = field(default_factory=list)

    @property
    def count(self) -> int:
        return len(self.bars)

    @property
    def u(self) -> float:
        if not self.bars:
            return _NAN
        return float(np.mean([b.u for b in self.bars]))

    @property
    def v(self) -> float:
        if not self.bars:
            return _NAN
        return float(np.mean([b.v for b in self.bars]))

    @property
    def area(self) -> float:
        return float(sum(b.area for b in self.bars))


@dataclass
class SlotObservation:
    """单个槽位的几何 + 灯效观测。"""

    theta: float
    u: float
    v: float
    depth: float
    radius: float
    lit_ratio: float
    valid: bool


@dataclass
class FrameDetection:
    """单帧检测结果（未去抖）。"""

    states: List[int]
    pending_valid: bool = False
    pending_index: int = 255
    pending_center: Tuple[float, float] = field(default_factory=nan_tuple)
    pending_theta: Optional[float] = None
    pending_bars: int = 0
    slot_centers: List[float] = field(default_factory=lambda: [_NAN] * (2 * TARGET_COUNT))
    thetas: List[float] = field(default_factory=lambda: [_NAN] * TARGET_COUNT)
    slot_ratios: List[float] = field(default_factory=lambda: [_NAN] * TARGET_COUNT)
    phase: Optional[float] = None
    confidence: float = 0.0
    bars: List[Bar] = field(default_factory=list)
    clusters: List[BarCluster] = field(default_factory=list)
    slots: List[Optional[SlotObservation]] = field(default_factory=list)
    image_size: Tuple[int, int] = (0, 0)
    process_ms: float = 0.0

    @property
    def visible_slots(self) -> int:
        return sum(1 for s in self.slots if s is not None and s.valid)


@dataclass
class TrackedDetection:
    """去抖后的对外输出（detector_node 直接映射到 RuneDetection）。"""

    states: List[int]
    pending_valid: bool
    pending_index: int
    pending_center: Tuple[float, float]
    slot_centers: List[float]
    thetas: List[float]
    slot_ratios: List[float]
    confidence: float
    active_count: int
    mode: str
    consecutive: int
    lost: int
    frame: Optional[FrameDetection] = None
    process_ms: float = 0.0
    pending_generation: int = 0

    @property
    def visible_slots(self) -> int:
        return 0 if self.frame is None else self.frame.visible_slots


#: 检测器工作模式（用于标注图左上角图例）
MODE_PENDING = "PENDING"
MODE_COAST = "COAST"
MODE_SEARCH = "SEARCH"
MODE_LOST = "LOST"


# ---------------------------------------------------------------------------
# 图像处理基础函数（单测可直接调用）
# ---------------------------------------------------------------------------
def hsv_mask(
    bgr: np.ndarray,
    ranges: Sequence[Tuple[np.ndarray, np.ndarray]],
    morph_kernel: int = 0,
) -> np.ndarray:
    """BGR 图 → 亮灯条二值 mask（多区间按位或，可选形态学开运算去噪）。"""
    if bgr is None or bgr.size == 0:
        return np.zeros((0, 0), dtype=np.uint8)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = None
    for lower, upper in ranges:
        part = cv2.inRange(hsv, lower, upper)
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    if mask is None:
        mask = np.zeros(bgr.shape[:2], dtype=np.uint8)
    if morph_kernel and morph_kernel >= 3:
        kernel = np.ones((int(morph_kernel), int(morph_kernel)), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return mask


def find_bars(mask: np.ndarray, params: DetectorParams, scale: float = 1.0) -> List[Bar]:
    """mask → 灯条列表（坐标换算回全分辨率）。"""
    if mask is None or mask.size == 0:
        return []
    num, _labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    bars: List[Bar] = []
    inv_scale = 1.0 / float(scale) if scale and scale > 0.0 else 1.0
    for i in range(1, num):
        area = float(stats[i, cv2.CC_STAT_AREA])
        if area < params.bar_area_min or area > params.bar_area_max:
            continue
        x = int(stats[i, cv2.CC_STAT_LEFT])
        y = int(stats[i, cv2.CC_STAT_TOP])
        w = int(stats[i, cv2.CC_STAT_WIDTH])
        h = int(stats[i, cv2.CC_STAT_HEIGHT])
        # 在 mask 坐标系里做精确最小外接矩形（用于长宽比过滤）
        ys, xs = np.nonzero(_labels[y:y + h, x:x + w] == i)
        if xs.size >= 5:
            pts = np.column_stack([xs, ys]).astype(np.float32)
            (_cx, _cy), (rw, rh), ang = cv2.minAreaRect(pts)
        else:
            rw, rh, ang = float(w), float(h), 0.0
        short_side, long_side = min(rw, rh), max(rw, rh)
        if short_side < params.bar_min_side or long_side > params.bar_max_side:
            continue
        if short_side > 0.0 and long_side / short_side > params.bar_max_aspect:
            continue
        bars.append(
            Bar(
                u=float(centroids[i][0]) * inv_scale,
                v=float(centroids[i][1]) * inv_scale,
                area=area * inv_scale * inv_scale,
                width=float(rw) * inv_scale,
                height=float(rh) * inv_scale,
                angle=float(ang),
            )
        )
    return bars


def cluster_bars(bars: Sequence[Bar], distance: float) -> List[BarCluster]:
    """按灯条中心像素距离做贪心并查集聚类（灯条数很少，O(n²) 足够）。"""
    n = len(bars)
    if n == 0:
        return []
    parent = list(range(n))

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    max_d2 = float(distance) ** 2
    for i in range(n):
        for j in range(i + 1, n):
            du = bars[i].u - bars[j].u
            dv = bars[i].v - bars[j].v
            if du * du + dv * dv <= max_d2:
                union(i, j)

    groups: dict = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(bars[i])
    clusters = [BarCluster(bars=sorted(g, key=lambda b: (b.v, b.u))) for g in groups.values()]
    clusters.sort(key=lambda c: (-c.count, -c.area))
    return clusters


def rotate_states(states: Sequence[int], shift: int) -> List[int]:
    """把槽位状态做循环移位：``out[k] = states[(k - shift) % 5]``。"""
    n = len(states)
    return [int(states[(k - int(shift)) % n]) for k in range(n)]


# ---------------------------------------------------------------------------
# 检测器
# ---------------------------------------------------------------------------
class RuneDetector:
    """单帧检测器：图像 + 云台角 → :class:`FrameDetection`。"""

    def __init__(self, params: DetectorParams, geometry: VisionGeometry) -> None:
        if params.side != geometry.side:
            raise ValueError(f"DetectorParams.side={params.side!r} 与 geometry.side={geometry.side!r} 不一致")
        self.params = params
        self.geom = geometry
        self._ranges = params.hsv_ranges()

    # ---------------------------------------------------------------- 工具
    def theta_of_pixel(self, u: float, v: float, yaw: float, pitch: float,
                       validate_radius: bool = True) -> Optional[float]:
        """像素 → 靶面平面 3D 点 → 极角 θ（与仿真 target_angles 同约定）。

        ``validate_radius`` 时额外校验反投影点到靶盘轴心的距离 ≈ 五靶半径（``target_radius``），
        可滤除场地线条 / 灯板背景等「不是靶面」的亮块（红方阈值必须包含场地红线时尤其重要）。
        """
        point = self.geom.backproject_to_rune_plane(float(u), float(v), float(yaw), float(pitch))
        if point is None:
            return None
        if validate_radius:
            radial = math.hypot(point[0] - self.geom.axis[0], point[2] - self.geom.axis[2])
            if abs(radial - self.geom.target_radius) > self.params.target_radius_tolerance:
                return None
        theta = self.geom.theta_of_point(point)
        return theta if math.isfinite(theta) else None

    def _slot_observation(self, theta: float, yaw: float, pitch: float,
                          mask: np.ndarray, scale: float) -> Optional[SlotObservation]:
        """把一个槽位角投影到图像并统计 ROI 亮像元比例。"""
        center = self.geom.target_center(float(theta))
        proj = self.geom.project(center, float(yaw), float(pitch))
        if proj is None:
            return None
        u, v = float(proj[0]), float(proj[1])
        if not (math.isfinite(u) and math.isfinite(v)):
            return None
        cam = self.geom.camera_center(float(yaw), float(pitch))
        depth = float(np.linalg.norm(center - cam))
        if depth <= 1e-3:
            return None
        radius = self.geom.fx * (self.geom.plate_size * 0.5) * self.params.roi_radius_scale / depth
        if radius < 2.0:
            return None
        h, w = mask.shape[:2]
        u_s, v_s, r_s = u * scale, v * scale, radius * scale
        valid = (0 <= u_s < w) and (0 <= v_s < h)
        ratio = self._circle_lit_ratio(mask, u_s, v_s, r_s) if valid else _NAN
        return SlotObservation(theta=float(theta), u=u, v=v, depth=depth, radius=float(radius),
                               lit_ratio=float(ratio), valid=bool(valid))

    @staticmethod
    def _circle_lit_ratio(mask: np.ndarray, u: float, v: float, radius: float) -> float:
        """圆形 ROI 内 mask 亮像元占比（0..1）；ROI 超出图像时按图内部分计算。"""
        if radius <= 0.5:
            return 0.0
        h, w = mask.shape[:2]
        r = int(math.ceil(radius))
        x0, x1 = max(0, int(math.floor(u)) - r), min(w, int(math.ceil(u)) + r + 1)
        y0, y1 = max(0, int(math.floor(v)) - r), min(h, int(math.ceil(v)) + r + 1)
        if x1 <= x0 or y1 <= y0:
            return 0.0
        roi = mask[y0:y1, x0:x1]
        if roi.size == 0:
            return 0.0
        yy, xx = np.ogrid[y0:y1, x0:x1]
        circle = (xx - u) ** 2 + (yy - v) ** 2 <= radius * radius
        area = int(np.count_nonzero(circle))
        if area <= 0:
            return 0.0
        return float(np.count_nonzero(roi[circle])) / float(area)

    # ---------------------------------------------------------------- 主入口
    def detect(self, bgr: np.ndarray, yaw: float, pitch: float,
               phase_hint: Optional[float] = None) -> FrameDetection:
        """单帧检测（无时间去抖）。``phase_hint`` 为上一帧的槽位相位，用于保持槽位编号连续。"""
        t0 = time.perf_counter()
        params = self.params
        result = FrameDetection(states=[TARGET_OFF] * TARGET_COUNT)
        if bgr is None or bgr.size == 0:
            result.process_ms = (time.perf_counter() - t0) * 1e3
            return result
        height, width = bgr.shape[:2]
        result.image_size = (width, height)

        scale = float(params.detect_scale) if params.detect_scale and params.detect_scale > 0.0 else 1.0
        img = bgr if abs(scale - 1.0) < 1e-6 else cv2.resize(
            bgr, (int(round(width * scale)), int(round(height * scale))), interpolation=cv2.INTER_AREA
        )
        mask = hsv_mask(img, self._ranges, params.morph_kernel)
        bars = find_bars(mask, params, scale=scale)
        clusters = cluster_bars(bars, params.cluster_distance)
        result.bars = bars
        result.clusters = clusters

        # ---- 1) pending 候选：灯条数 ≥ pending_min_bars 的簇 ----
        pending_cluster: Optional[BarCluster] = None
        pending_cluster_theta: Optional[float] = None
        for cluster in clusters:
            if cluster.count < params.pending_min_bars:
                continue
            theta = self.theta_of_pixel(cluster.u, cluster.v, yaw, pitch)
            if theta is None:
                continue  # 不在靶心圆环上 → 视为场地亮块
            pending_cluster = cluster
            pending_cluster_theta = theta
            break  # clusters 已按 (count, area) 降序

        phase: Optional[float] = None
        pending_theta: Optional[float] = None
        pending_center = nan_tuple()
        pending_bars = 0
        if pending_cluster is not None and pending_cluster_theta is not None:
            phase = pending_cluster_theta
            pending_theta = pending_cluster_theta
            pending_center = (pending_cluster.u, pending_cluster.v)
            pending_bars = pending_cluster.count

        # ---- 2) 没有 pending 簇时：用 active 簇 / 上一帧相位维持槽位相位 ----
        if phase is None:
            phase = self._estimate_phase_from_active(clusters, yaw, pitch, phase_hint)

        # ---- 3) 5 槽位几何 + ROI 亮比 ----
        slots: List[Optional[SlotObservation]] = []
        thetas: List[float] = []
        slot_centers: List[float] = []
        slot_ratios: List[float] = []
        if phase is None:
            result.slots = [None] * TARGET_COUNT
            result.process_ms = (time.perf_counter() - t0) * 1e3
            return result

        for k in range(TARGET_COUNT):
            theta = wrap_pi(phase + k * TARGET_STEP)
            obs = self._slot_observation(theta, yaw, pitch, mask, scale)
            slots.append(obs)
            thetas.append(float(theta))
            slot_ratios.append(obs.lit_ratio if obs is not None else _NAN)
            if obs is not None and obs.valid:
                slot_centers.extend([obs.u, obs.v])
            else:
                slot_centers.extend([_NAN, _NAN])

        # ---- 4) 状态判定 ----
        states = [TARGET_OFF] * TARGET_COUNT
        pending_index = 255
        if pending_cluster is not None:
            pending_index = 0  # 相位即 pending 簇中心，pending 槽位固定为 0
        else:
            best_ratio, best_k = -1.0, None
            for k, ratio in enumerate(slot_ratios):
                if math.isfinite(ratio) and ratio >= params.slot_lit_ratio_pending and ratio > best_ratio:
                    best_ratio, best_k = ratio, k
            if best_k is not None:
                pending_index = best_k
                obs = slots[best_k]
                assert obs is not None
                pending_center = (obs.u, obs.v)
                pending_theta = obs.theta
                pending_bars = params.pending_min_bars

        for k, ratio in enumerate(slot_ratios):
            if k == pending_index:
                states[k] = TARGET_PENDING
            elif math.isfinite(ratio) and ratio >= params.slot_lit_ratio_active:
                states[k] = TARGET_ACTIVE

        # ---- 5) 置信度（灯条数 + 亮比余量 + 可见槽位数）----
        if pending_index != 255:
            ratio = slot_ratios[pending_index]
            ratio_margin = min(1.0, ratio / max(1e-6, 2.0 * params.slot_lit_ratio_pending)) if math.isfinite(ratio) else 0.0
            if pending_cluster is not None:
                conf = 0.45 + 0.13 * min(pending_bars, 4) + 0.10 * ratio_margin
            else:
                conf = 0.40 + 0.12 * min(pending_bars, 4) + 0.10 * ratio_margin
        else:
            conf = 0.10 if any(s is not None and s.valid for s in slots) else 0.0
        visible = sum(1 for s in slots if s is not None and s.valid)
        conf *= 0.70 + 0.06 * visible
        result.confidence = float(max(0.0, min(0.99, conf)))
        result.slots = slots
        result.thetas = thetas
        result.slot_centers = slot_centers
        result.slot_ratios = slot_ratios
        result.states = states
        result.pending_valid = pending_index != 255
        result.pending_index = pending_index
        result.pending_center = pending_center
        result.pending_theta = pending_theta
        result.pending_bars = pending_bars
        result.phase = phase
        result.process_ms = (time.perf_counter() - t0) * 1e3
        return result

    def _estimate_phase_from_active(
        self,
        clusters: Sequence[BarCluster],
        yaw: float,
        pitch: float,
        phase_hint: Optional[float],
    ) -> Optional[float]:
        """用 2 灯条的 active 簇（或其质心极角）估计槽位相位，保持编号连续。"""
        candidates: List[Tuple[float, BarCluster]] = []
        for cluster in clusters:
            if cluster.count != self.params.active_min_bars:
                continue
            theta = self.theta_of_pixel(cluster.u, cluster.v, yaw, pitch)
            if theta is not None:
                candidates.append((theta, cluster))
        if not candidates:
            return None if phase_hint is None else float(phase_hint)

        if phase_hint is None:
            return float(candidates[0][0])

        best_phase = None
        best_resid = None
        for theta, _cluster in candidates:
            shift = int(round(wrap_pi(theta - phase_hint) / TARGET_STEP))
            candidate_phase = wrap_pi(phase_hint + shift * TARGET_STEP)
            resid = abs(wrap_pi(theta - candidate_phase))
            if best_resid is None or resid < best_resid:
                best_resid = resid
                best_phase = candidate_phase
        return float(best_phase) if best_phase is not None else float(phase_hint)


# ---------------------------------------------------------------------------
# 时间去抖 / 槽位管理
# ---------------------------------------------------------------------------
class DetectionTracker:
    """把逐帧 :class:`FrameDetection` 变成稳定的对外输出。

    去抖规则（任务书 §2.4 M3.2）：

    * pending 簇必须连续 ``debounce_frames`` 帧出现且极角连续，``pending_valid`` 才置 true；
    * pending 丢失不超过 ``max_lost_frames`` 帧时保持上次输出（coasting），confidence 按
      ``coast_confidence_decay`` 指数衰减（衰减到 <0.35 后火控自然停火，避免用过期目标射击）；
    * 非 pending 槽位的 ACTIVE/OFF 用 ``state_debounce_frames`` 帧去抖，抑制亮比抖动；
    * pending 切换时按 72° 循环移位做槽位编号连续映射；
    * 只有“新 pending 目标被去抖接受”才递增 ``pending_generation``（换靶/阶段重置/
      丢失后重新捕获），同一 pending 靶随机关连续旋转不递增。
    """

    def __init__(self, detector: RuneDetector) -> None:
        self.detector = detector
        self.params = detector.params
        self.geom = detector.geom

        self._phase: Optional[float] = None
        self._last_pending_theta: Optional[float] = None
        self._consecutive = 0
        self._lost = 0
        self._filter_states: Optional[List[int]] = None
        self._filter_phase: Optional[float] = None
        self._change_counts = [0] * TARGET_COUNT
        self._last_output: Optional[TrackedDetection] = None
        self._last_confidence = 0.0
        self._generation = 0
        self._have_accepted_pending = False
        self._accepted_pending_theta: Optional[float] = None

    # ---------------------------------------------------------------- 工具
    @property
    def phase(self) -> Optional[float]:
        """当前槽位相位（pending 靶极角）；None 表示尚未锁定。"""
        return self._phase

    @property
    def last_output(self) -> Optional["TrackedDetection"]:
        return self._last_output

    def reset(self) -> None:
        self._phase = None
        self._last_pending_theta = None
        self._consecutive = 0
        self._lost = 0
        self._filter_states = None
        self._filter_phase = None
        self._change_counts = [0] * TARGET_COUNT
        self._last_output = None
        self._last_confidence = 0.0
        self._have_accepted_pending = False
        self._accepted_pending_theta = None

    def _update_filter_states(self, frame: FrameDetection) -> List[int]:
        """槽位级去抖（含 pending 切换导致的循环移位）。"""
        target = [int(s) for s in frame.states]
        if self._filter_states is None or self._filter_phase is None or frame.phase is None:
            self._filter_states = list(target)
            self._filter_phase = frame.phase
            self._change_counts = [0] * TARGET_COUNT
            return list(self._filter_states)

        shift = int(round(wrap_pi(frame.phase - self._filter_phase) / TARGET_STEP))
        if shift:
            # 新相位 = 旧相位 + shift·72° → 新槽位 k 对应旧槽位 k+shift
            self._filter_states = rotate_states(self._filter_states, -shift)
            self._change_counts = [self._change_counts[(k + shift) % TARGET_COUNT] for k in range(TARGET_COUNT)]
        n = self.params.state_debounce_frames
        for k in range(TARGET_COUNT):
            if target[k] == self._filter_states[k]:
                self._change_counts[k] = 0
                continue
            self._change_counts[k] += 1
            if self._change_counts[k] >= max(1, n):
                self._filter_states[k] = target[k]
                self._change_counts[k] = 0
        # pending 槽位立即生效（合法性已由 pending 去抖保证），避免命中确认延迟
        if frame.pending_valid and 0 <= frame.pending_index < TARGET_COUNT:
            self._filter_states[frame.pending_index] = TARGET_PENDING
        self._filter_phase = frame.phase
        return list(self._filter_states)

    # ---------------------------------------------------------------- 主入口
    def update(self, frame: FrameDetection) -> TrackedDetection:
        pending_seen = bool(frame.pending_valid)
        if pending_seen:
            theta = frame.pending_theta
            if (
                self._last_pending_theta is not None
                and theta is not None
                and abs(wrap_pi(theta - self._last_pending_theta)) <= 0.5 * TARGET_STEP
            ):
                self._consecutive += 1
            else:
                self._consecutive = 1
            self._last_pending_theta = theta
            self._lost = 0
        else:
            self._lost += 1
            if self._lost > max(0, self.params.max_lost_frames):
                self._consecutive = 0
                self._last_pending_theta = None
                self._filter_states = None
                self._filter_phase = None
                self._phase = None
                self._have_accepted_pending = False
                self._accepted_pending_theta = None

        if frame.phase is not None:
            self._phase = float(frame.phase)

        valid = self._consecutive >= max(1, self.params.debounce_frames) and self._lost <= max(
            0, self.params.max_lost_frames
        )

        if valid and pending_seen:
            # 新目标判定：首次接受；或相对上次已接受的 pending 极角跳变超过半个槽位
            accepted_theta = frame.pending_theta
            is_new = not self._have_accepted_pending
            if (
                not is_new
                and accepted_theta is not None
                and self._accepted_pending_theta is not None
                and abs(wrap_pi(accepted_theta - self._accepted_pending_theta)) > 0.5 * TARGET_STEP
            ):
                is_new = True
            if is_new:
                self._generation += 1
            self._have_accepted_pending = True
            if accepted_theta is not None:
                self._accepted_pending_theta = accepted_theta
            filtered = self._update_filter_states(frame)
            out = TrackedDetection(
                states=[int(s) for s in filtered],
                pending_valid=True,
                pending_index=int(frame.pending_index),
                pending_center=(float(frame.pending_center[0]), float(frame.pending_center[1])),
                slot_centers=[float(x) for x in frame.slot_centers],
                thetas=[float(x) for x in frame.thetas],
                slot_ratios=[float(x) for x in frame.slot_ratios],
                confidence=float(frame.confidence),
                active_count=int(sum(1 for s in filtered if s == TARGET_ACTIVE)),
                mode=MODE_PENDING,
                consecutive=self._consecutive,
                lost=self._lost,
                frame=frame,
                process_ms=frame.process_ms,
                pending_generation=self._generation,
            )
            self._last_confidence = out.confidence
            self._last_output = out
            return out

        if valid and not pending_seen and self._last_output is not None and self._last_output.pending_valid:
            # coasting：保持上次几何/状态，只按丢失帧数衰减置信度
            last = self._last_output
            decay = float(self.params.coast_confidence_decay) ** max(1, self._lost)
            conf = float(max(0.0, min(0.99, self._last_confidence * decay)))
            out = TrackedDetection(
                states=list(last.states),
                pending_valid=True,
                pending_index=last.pending_index,
                pending_center=last.pending_center,
                slot_centers=list(last.slot_centers),
                thetas=list(last.thetas),
                slot_ratios=list(last.slot_ratios),
                confidence=conf,
                active_count=last.active_count,
                mode=MODE_COAST,
                consecutive=self._consecutive,
                lost=self._lost,
                frame=frame,
                process_ms=frame.process_ms,
                pending_generation=self._generation,
            )
            self._last_output = out
            return out

        # 无效：不输出 pending；ACTIVE/OFF 仍按帧结果给出（清掉可疑 PENDING）
        filtered = self._update_filter_states(frame) if frame.phase is not None else [TARGET_OFF] * TARGET_COUNT
        states = [TARGET_OFF if s == TARGET_PENDING else int(s) for s in filtered]
        if frame.phase is not None:
            slot_centers = [float(x) for x in frame.slot_centers]
            thetas = [float(x) for x in frame.thetas]
            ratios = [float(x) for x in frame.slot_ratios]
        else:
            slot_centers = [_NAN] * (2 * TARGET_COUNT)
            thetas = [_NAN] * TARGET_COUNT
            ratios = [_NAN] * TARGET_COUNT
        out = TrackedDetection(
            states=states,
            pending_valid=False,
            pending_index=255,
            pending_center=nan_tuple(),
            slot_centers=slot_centers,
            thetas=thetas,
            slot_ratios=ratios,
            confidence=float(min(0.30, frame.confidence)),
            active_count=int(sum(1 for s in states if s == TARGET_ACTIVE)),
            mode=MODE_SEARCH if frame.phase is not None else MODE_LOST,
            consecutive=self._consecutive,
            lost=self._lost,
            frame=frame,
            process_ms=frame.process_ms,
            pending_generation=self._generation,
        )
        self._last_output = out
        return out
