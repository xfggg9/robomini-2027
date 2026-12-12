"""OV9281 黑白相机的灯条预处理（灰度域）。

现实路径原来使用 HSV 蓝/红 mask；OV9281 为黑白传感器，没有色相信息。
本模块只做“灰度图 → 亮/暗灯条 mask”，不改变后续 5 靶板拟合与二维跟随。

可借鉴的公开实现（只借鉴结构/参数，不复制代码）：
- RMVL `RuneDetectorParam`：灰度阈值、轮廓面积、同心度/层级约束；
- WUST-RM awakening `docs/algorithm/detect.md`：灰度阈值 + 形态学 +
  findContours(RETR_TREE) + 轮廓几何/层级 + 候选点距离聚类；
- OpenCV：Otsu/自适应阈值、形态学、findContours。

所有阈值/形态学参数均由 ROS 参数下发，默认值只是**到货后待整定初值**，
不是对 OV9281/4 mm/50° 的最终标定。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class MonoParams:
    """灰度灯条 mask 参数；全部可在 real.yaml 调整。"""

    threshold_mode: str = "otsu"       # otsu / fixed / adaptive
    threshold: int = 180               # fixed 模式使用；TBD 到货后整定
    invert: bool = False               # False=亮灯条；True=暗灯条
    blur_kernel: int = 3               # 0/1=不模糊；>=3 且必须奇数
    clahe_clip_limit: float = 0.0      # <=0 关闭 CLAHE
    clahe_grid: int = 8
    adaptive_block: int = 31           # adaptive 模式；必须奇数 >=3
    adaptive_c: float = -5.0           # adaptive 模式常数
    morph_kernel: int = 0              # 0=不做形态学；>=3 使用
    morph_mode: str = "open"            # open / close

    def __post_init__(self) -> None:
        if self.threshold_mode not in ("otsu", "fixed", "adaptive"):
            raise ValueError("threshold_mode 只能是 otsu / fixed / adaptive")
        if not 0 <= int(self.threshold) <= 255:
            raise ValueError("threshold 必须在 0..255")
        if self.blur_kernel not in (0, 1) and (self.blur_kernel < 3 or self.blur_kernel % 2 == 0):
            raise ValueError("blur_kernel 必须是 0/1 或 >=3 的奇数")
        if self.clahe_grid < 1:
            raise ValueError("clahe_grid 必须 >=1")
        if self.adaptive_block < 3 or self.adaptive_block % 2 == 0:
            raise ValueError("adaptive_block 必须是 >=3 的奇数")
        if self.morph_kernel not in (0, 1) and (self.morph_kernel < 3 or self.morph_kernel % 2 == 0):
            raise ValueError("morph_kernel 必须是 0/1 或 >=3 的奇数")
        if self.morph_mode not in ("open", "close"):
            raise ValueError("morph_mode 只能是 open / close")


def to_gray(bgr: np.ndarray) -> np.ndarray:
    if bgr is None or bgr.size == 0:
        raise ValueError("空图像")
    if bgr.ndim == 2:
        return bgr
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)


def mono_mask(bgr: np.ndarray, params: MonoParams) -> np.ndarray:
    """BGR/灰度 → 单通道二值 mask（灯条为白 255）。"""
    gray = to_gray(bgr)
    if params.clahe_clip_limit > 0:
        clahe = cv2.createCLAHE(
            clipLimit=float(params.clahe_clip_limit),
            tileGridSize=(int(params.clahe_grid), int(params.clahe_grid)),
        )
        gray = clahe.apply(gray)
    if params.blur_kernel >= 3:
        gray = cv2.GaussianBlur(gray, (int(params.blur_kernel), int(params.blur_kernel)), 0)

    if params.threshold_mode == "otsu":
        mode = cv2.THRESH_BINARY_INV if params.invert else cv2.THRESH_BINARY
        _, mask = cv2.threshold(gray, 0, 255, mode + cv2.THRESH_OTSU)
    elif params.threshold_mode == "fixed":
        mode = cv2.THRESH_BINARY_INV if params.invert else cv2.THRESH_BINARY
        _, mask = cv2.threshold(gray, int(params.threshold), 255, mode)
    else:
        mode = cv2.THRESH_BINARY_INV if params.invert else cv2.THRESH_BINARY
        mask = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, mode,
            int(params.adaptive_block), float(params.adaptive_c),
        )

    if params.morph_kernel >= 3:
        kernel = np.ones((int(params.morph_kernel),) * 2, dtype=np.uint8)
        op = cv2.MORPH_OPEN if params.morph_mode == "open" else cv2.MORPH_CLOSE
        mask = cv2.morphologyEx(mask, op, kernel)
    return mask
