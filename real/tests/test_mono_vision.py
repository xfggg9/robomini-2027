"""OV9281 灰度灯条 mask 的 host 测试（无需 ROS/相机）。"""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from real.mono_vision import MonoParams, mono_mask, to_gray


def _scene(bright_bars: bool = True) -> np.ndarray:
    img = np.full((240, 320, 3), 20, dtype=np.uint8)
    color = (245, 245, 245) if bright_bars else (5, 5, 5)
    # 三根竖条，模拟 pending 灯条
    for x in (80, 140, 200):
        cv2.rectangle(img, (x, 70), (x + 8, 170), color, -1)
    return img


def test_to_gray_and_bright_fixed_mask():
    img = _scene(True)
    mask = mono_mask(img, MonoParams(threshold_mode="fixed", threshold=180, blur_kernel=1))
    assert mask.shape == img.shape[:2]
    assert mask.dtype == np.uint8
    assert (mask > 0).sum() > 3 * 8 * 90 * 0.5


def test_dark_bars_use_invert():
    img = _scene(False)
    mask = mono_mask(img, MonoParams(threshold_mode="fixed", threshold=80, invert=True, blur_kernel=1))
    assert (mask > 0).sum() > 1000


def test_otsu_and_adaptive_run():
    img = _scene(True)
    for p in (
        MonoParams(threshold_mode="otsu", blur_kernel=3),
        MonoParams(threshold_mode="adaptive", blur_kernel=1, adaptive_block=31, adaptive_c=5),
    ):
        mask = mono_mask(img, p)
        assert mask.shape == img.shape[:2]
        assert mask.max() == 255


def test_morphology_and_invalid_params():
    img = _scene(True)
    mask = mono_mask(img, MonoParams(threshold_mode="fixed", threshold=180, blur_kernel=1,
                                     morph_kernel=3, morph_mode="close"))
    assert mask.shape == img.shape[:2]
    with pytest.raises(ValueError):
        MonoParams(threshold_mode="not-a-mode")
    with pytest.raises(ValueError):
        MonoParams(adaptive_block=30)
    with pytest.raises(ValueError):
        MonoParams(blur_kernel=4)
    with pytest.raises(ValueError):
        to_gray(np.zeros((0, 0, 3), dtype=np.uint8))
