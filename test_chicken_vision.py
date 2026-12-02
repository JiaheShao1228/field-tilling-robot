#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Unit tests for chicken_vision_core using synthetic frames."""
import unittest
import numpy as np
import sys
sys.path.insert(0, 'patrol_integration')
from chicken_vision_core import detect, yellow_mask


def floor(h=480, w=640, color=(120, 120, 118)):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:, :] = color
    # 轻微纹理噪声，模拟地面。用确定性条纹代替 numpy.random：部分 Windows
    # 机器上 mtrand DLL 被应用控制策略拦截，测试会 ImportError。
    yy, xx = np.ogrid[:h, :w]
    noise = (((xx * 7 + yy * 13) % 13) - 6).astype(np.int16)[:, :, None]
    img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)
    return img


def add_tape(img, y0=320, y1=332, x0=120, x1=520, color=(235, 200, 45)):
    """A长条地贴：又宽又薄，正是现场那条黄胶带的形状。"""
    img[y0:y1, x0:x1] = color
    return img


def add_diagonal_tape(img, color=(235, 200, 45), width=5, offset=520):
    """斜放的细线：外接框接近方形，但填充率极低。"""
    yy, xx = np.ogrid[:img.shape[0], :img.shape[1]]
    band = np.abs((xx + yy) - offset) <= width
    band[:int(img.shape[0] * 0.25)] = False
    img[band] = color
    return img


def add_sparse_mark(img, color=(235, 200, 45)):
    """胶带+阴影连成的稀疏块：18x30、填充率 0.33，现场确实出现过。"""
    y0, x0 = 330, 300
    img[y0:y0 + 30, x0 + 6:x0 + 10] = color   # 竖条 4x30
    img[y0:y0 + 4, x0:x0 + 18] = color        # 顶部横条 18x4
    return img


def add_body(img, cy=380, cx=320, half_w=20, half_h=14, color=(235, 200, 45)):
    """有厚度的小鸡正面：宽略大于高，但不是细长条。"""
    img[cy - half_h:cy + half_h, cx - half_w:cx + half_w] = color
    return img


def add_yellow_chick(img, cy=300, cx=320, r=22, color=(235, 200, 45)):
    yy, xx = np.ogrid[:img.shape[0], :img.shape[1]]
    disk = (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r
    img[disk] = color
    return img


class ChickenVisionTest(unittest.TestCase):
    def test_empty_floor_no_chicken(self):
        img = floor()
        r = detect(img, min_area=150)
        self.assertFalse(r['chicken'], '空地面不应检测到小鸡')

    def test_yellow_chick_detected(self):
        img = add_yellow_chick(floor())
        r = detect(img, min_area=150)
        self.assertTrue(r['chicken'], '黄色小鸡应被检测到: %s' % r)
        self.assertGreaterEqual(r['area'], 150)

    def test_small_yellow_dot_ignored(self):
        img = floor()
        img[300:305, 320:325] = (235, 200, 45)  # 5x5 小噪点
        r = detect(img, min_area=150)
        self.assertFalse(r['chicken'], '小黄点不应误检')

    def test_white_card_no_chicken(self):
        img = floor()
        img[100:400, 100:400] = (245, 245, 245)  # 白纸板
        r = detect(img, min_area=150)
        self.assertFalse(r['chicken'], '白纸板不应误检')

    def test_roi_top_ignores_upper_yellow(self):
        img = floor()
        add_yellow_chick(img, cy=40, cx=320, r=25)  # 画面顶部黄灯
        r = detect(img, min_area=150, roi_top=0.25)
        self.assertFalse(r['chicken'], '顶部区域应被 ROI 忽略')

    def test_bottom_chick_detected_with_roi(self):
        img = floor()
        add_yellow_chick(img, cy=380, cx=320, r=25)
        r = detect(img, min_area=150, roi_top=0.25)
        self.assertTrue(r['chicken'], '下方小鸡应被检测到')

    def test_stride_downsample_still_detects(self):
        # 降采样是为了把单帧耗时压到 stale_after 以内，不能牺牲检出。
        img = add_yellow_chick(floor(), cy=380, cx=320, r=25)
        full = detect(img, min_area=150, roi_top=0.25)
        half = detect(img, min_area=150, roi_top=0.25, stride=2)
        self.assertTrue(full['chicken'])
        self.assertTrue(half['chicken'], 'stride=2 仍应检测到小鸡: %s' % half)
        # area 已折算回原分辨率，两者应接近
        self.assertGreater(half['area'], full['area'] * 0.5)
        self.assertLess(half['area'], full['area'] * 1.6)

    def test_stride_ignores_small_dot(self):
        img = floor()
        img[380:386, 320:326] = (235, 200, 45)  # 6x6 小噪点
        r = detect(img, min_area=150, roi_top=0.25, stride=2)
        self.assertFalse(r['chicken'], 'stride=2 下小黄点仍不应误检')

    def test_stride_keeps_roi_rule(self):
        img = floor()
        add_yellow_chick(img, cy=40, cx=320, r=25)  # 画面顶部黄灯
        r = detect(img, min_area=150, roi_top=0.25, stride=3)
        self.assertFalse(r['chicken'], '降采样后顶部 ROI 仍应忽略')

    def test_long_tape_ignored(self):
        # 现场实测：黄胶带命中帧是 9x24~9x30（stride=3），长宽比 2.67~3.67。
        img = add_tape(floor())
        r = detect(img, min_area=150, roi_top=0.30, stride=3,
                   s_min=130, max_aspect=2.2, min_fill=0.42)
        self.assertFalse(r['chicken'], '细长黄胶带不应判成小鸡: %s' % r)
        self.assertGreaterEqual(r['raw_area'], 150)

    def test_diagonal_tape_ignored(self):
        img = add_diagonal_tape(floor())
        r = detect(img, min_area=150, roi_top=0.30, stride=3,
                   s_min=130, max_aspect=2.2, min_fill=0.42)
        self.assertFalse(r['chicken'], '斜细线不应判成小鸡: %s' % r)
        self.assertGreaterEqual(r['raw_area'], 150)

    def test_sparse_merged_tape_ignored(self):
        img = add_sparse_mark(floor())
        r = detect(img, min_area=150, roi_top=0.30,
                   max_aspect=2.2, min_fill=0.42)
        self.assertFalse(r['chicken'], '稀疏杂线不应判成小鸡: %s' % r)
        self.assertGreaterEqual(r['raw_area'], 150)

    def test_thick_body_still_detected(self):
        # 真小鸡有厚度、不是压扁的条：宽高接近，过滤不能误杀。
        img = add_body(floor())
        r = detect(img, min_area=150, roi_top=0.30, stride=3,
                   s_min=130, max_aspect=2.2, min_fill=0.42)
        self.assertTrue(r['chicken'], '有厚度的鸡身应被检测: %s' % r)


if __name__ == '__main__':
    unittest.main()
