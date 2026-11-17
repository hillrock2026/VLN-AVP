#!/usr/bin/env python3
"""CAP-12-DEMO-02: build the Chinese VLN-AVP intelligence/recovery demo video.

Post-production only. Reads real Episode evidence (JSON + PNG + the DEMO-01
MP4), renders a 1920x1080 / 25 fps H.264 video with Chinese chapter titles,
Chinese subtitles and Chinese status panels, and writes case metadata.

No CARLA process is started, no vehicle moves, no production planner or
Agent-Kernel code is imported or modified.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Optional

import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[1]
EVIDENCE_ROOT = REPO_ROOT / "docs" / "evidence"
OUT_ROOT = EVIDENCE_ROOT / "cap-12-demo-02" / "run-01"

DEMO01 = EVIDENCE_ROOT / "cap-12-demo-01" / "run-01"
CASE_B = (
    EVIDENCE_ROOT
    / "vln-avp-cap-12-01-04b-real-01"
    / "S4_w7_short_aisle"
    / "run_01"
)
CASE_C = EVIDENCE_ROOT / "vln-avp-cap-12-02-01" / "S4_w7_recovery_r4"
CASE_D = EVIDENCE_ROOT / "vln-avp-cap-12-03-03" / "mh_w7_090_run_01"

DEMO_VIDEO = DEMO01 / "video" / "vln_avp_parking_demo.mp4"

W, H = 1920, 1080
FPS = 25
FONT_REGULAR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"

BG_TOP = (8, 15, 27)
BG_BOTTOM = (11, 25, 42)
PANEL = (14, 27, 44)
PANEL_2 = (18, 34, 54)
LINE = (38, 62, 90)
TEXT = (240, 246, 255)
MUTED = (158, 178, 202)
ACCENT = (44, 182, 255)
GREEN = (52, 211, 153)
AMBER = (245, 185, 66)
RED = (255, 107, 107)
PURPLE = (167, 139, 250)

CHAPTERS = [
    "序章 · 一段真实运行的记录",
    "第一章 · VLN-AVP 是什么",
    "第二章 · 目标绑定恢复",
    "第三章 · 遮挡下的多视角恢复",
    "第四章 · 转向超限与路径恢复",
    "第五章 · 证据不足时安全停止",
    "第六章 · 完整泊车闭环",
    "第七章 · 总结",
]

STAGE_CN = {
    "GOAL_UNDERSTANDING": "泊车目标理解",
    "TARGET_BINDING": "目标车位绑定",
    "APPROACH": "接近路径规划",
    "TARGET_VERIFICATION": "目标车位验证",
    "ALIGNMENT": "车辆姿态对准",
    "ENTRY": "进入目标车位",
    "POSE_REFINEMENT": "最终停车姿态微调",
    "FINAL_VERIFICATION": "最终泊车验证",
    "COMPLETED": "泊车完成",
    "INITIALIZING": "初始化",
}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def _font(size: int, *, bold: bool = False) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REGULAR, size)


F_TITLE = _font(76, bold=True)
F_H1 = _font(58, bold=True)
F_H2 = _font(40, bold=True)
F_H3 = _font(30, bold=True)
F_BODY = _font(32)
F_BODY_S = _font(27)
F_SMALL = _font(22)
F_TINY = _font(18)
F_NUM = _font(64, bold=True)
F_NUM_S = _font(44, bold=True)
F_OPEN = _font(88, bold=True)


def _wrap(text: str, font: ImageFont.FreeTypeFont, max_width: int) -> list[str]:
    import re

    lines: list[str] = []
    for paragraph in str(text).split("\n"):
        current = ""
        for token in re.findall(
            r"[A-Za-z0-9_.:+/%°\-]+|[\u4e00-\u9fff]|.", paragraph
        ):
            probe = current + token
            if font.getlength(probe) <= max_width or not current:
                current = probe
            else:
                lines.append(current.rstrip())
                current = token.lstrip()
        lines.append(current)
    return [line for line in lines if line != ""] or [""]


def _draw_wrapped(
    draw: ImageDraw.ImageDraw,
    xy: tuple[int, int],
    text: str,
    font: ImageFont.FreeTypeFont,
    fill,
    max_width: int,
    line_gap: int = 8,
) -> int:
    x, y = xy
    lines = _wrap(text, font, max_width)
    for line in lines:
        draw.text((x, y), line, font=font, fill=fill)
        y += font.size + line_gap
    return y


def _chip(
    draw: ImageDraw.ImageDraw,
    xy: tuple[int, int],
    text: str,
    font: ImageFont.FreeTypeFont,
    *,
    fg=TEXT,
    bg=PANEL_2,
    border=LINE,
) -> tuple[int, int, int, int]:
    x, y = xy
    width = int(font.getlength(text)) + 34
    height = font.size + 20
    draw.rounded_rectangle(
        (x, y, x + width, y + height), radius=12, fill=bg, outline=border, width=1
    )
    draw.text((x + 17, y + 9), text, font=font, fill=fg)
    return (x, y, x + width, y + height)


def _background() -> Image.Image:
    img = Image.new("RGB", (W, H), BG_TOP)
    draw = ImageDraw.Draw(img)
    for y in range(H):
        t = y / max(1, H - 1)
        color = tuple(
            int(BG_TOP[index] * (1 - t) + BG_BOTTOM[index] * t)
            for index in range(3)
        )
        draw.line((0, y, W, y), fill=color)
    return img


BASE_BG = _background()


@dataclass
class Scene:
    kind: str
    duration: float
    chapter: int
    title: str = ""
    subtitle: str = ""
    bullets: list[str] = field(default_factory=list)
    cues: list[tuple[float, float, str]] = field(default_factory=list)
    payload: dict = field(default_factory=dict)
    case_tag: str = ""
    episode_tag: str = ""
    evidence_tag: str = ""

    def cue(self, t: float) -> str:
        if not self.cues:
            return self.subtitle
        frac = 0.0 if self.duration <= 0 else t / self.duration
        for start, end, text in self.cues:
            if start <= frac < end:
                return text
        return self.cues[-1][2]


def _header(
    img: Image.Image,
    chapter: int,
    case_tag: str = "",
    episode_tag: str = "",
    evidence_tag: str = "",
) -> None:
    draw = ImageDraw.Draw(img, "RGBA")
    draw.rectangle((0, 0, W, 6), fill=ACCENT)
    draw.text((70, 30), "VLN-AVP · 智能自主泊车系统", font=F_H3, fill=TEXT)
    draw.text(
        (70, 72),
        "真实 CARLA 运行记录 · 中文技术演示 · 无模拟动画",
        font=F_SMALL,
        fill=MUTED,
    )
    right = W - 70
    if case_tag:
        width = int(F_H3.getlength(case_tag)) + 34
        right -= width
        draw.rounded_rectangle(
            (right, 34, right + width, 74),
            radius=12,
            fill=(20, 44, 70),
            outline=ACCENT,
            width=1,
        )
        draw.text((right + 17, 41), case_tag, font=F_H3, fill=ACCENT)
    if episode_tag:
        draw.text(
            (W - 70 - int(F_SMALL.getlength(episode_tag)), 82),
            episode_tag,
            font=F_SMALL,
            fill=GREEN,
        )
    if evidence_tag:
        draw.text(
            (W - 70 - int(F_TINY.getlength(evidence_tag)), 116),
            evidence_tag,
            font=F_TINY,
            fill=MUTED,
        )
    draw.line((70, 128, W - 70, 128), fill=LINE, width=1)
    chapter_text = (
        f"序章 · {CHAPTERS[0].split('·', 1)[-1].strip()}"
        if chapter == 0
        else f"第 {chapter} / 7 章 · {CHAPTERS[chapter]}"
    )
    draw.text((70, 112), chapter_text, font=F_TINY, fill=MUTED)


def _footer(img: Image.Image, text: str, chapter: int, progress: float) -> None:
    draw = ImageDraw.Draw(img, "RGBA")
    lines = _wrap(text, F_BODY, 1640)[:2]
    box_height = 54 + len(lines) * 44
    top = 1044 - box_height
    draw.rounded_rectangle(
        (70, top, W - 70, 1044), radius=16, fill=(8, 18, 31), outline=LINE, width=1
    )
    draw.rectangle((70, top + 14, 76, 1030), fill=ACCENT)
    y = top + 14
    for line in lines:
        draw.text((100, y), line, font=F_BODY, fill=TEXT)
        y += 44
    draw.rectangle((70, 1056, W - 70, 1062), fill=(28, 45, 66))
    draw.rectangle(
        (70, 1056, 70 + int((W - 140) * max(0.0, min(1.0, progress))), 1062),
        fill=ACCENT,
    )


def _card(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    draw.text((1500, 170), f"{scene.chapter:02d}", font=_font(240, bold=True), fill=(20, 36, 56))
    if scene.kind == "open":
        draw.text((140, 250), "VLN-AVP", font=_font(120, bold=True), fill=TEXT)
        draw.text(
            (146, 400),
            "从自主泊车到智能决策与故障恢复",
            font=_font(56, bold=True),
            fill=ACCENT,
        )
        draw.line((146, 500, 720, 500), fill=ACCENT, width=4)
        _draw_wrapped(
            draw,
            (146, 548),
            scene.subtitle,
            F_BODY,
            (206, 220, 238),
            1280,
            12,
        )
        for index, bullet in enumerate(scene.bullets):
            y = 660 + index * 62
            draw.ellipse((150, y + 12, 166, y + 28), fill=ACCENT)
            draw.text((190, y), bullet, font=F_BODY, fill=TEXT)
        draw.text(
            (146, 872),
            "ZDTaichu5.0-9B · Agent-Kernel · CARLA 0.10.0",
            font=F_SMALL,
            fill=GREEN,
        )
        return img
    draw.text((130, 210), scene.title, font=F_H1, fill=TEXT)
    draw.line((134, 296, 134 + min(620, int(F_H1.getlength(scene.title))), 296), fill=ACCENT, width=4)
    y = 340
    if scene.subtitle:
        y = _draw_wrapped(draw, (134, y), scene.subtitle, F_H2, (198, 216, 238), 1240, 10) + 18
    for bullet in scene.bullets:
        draw.ellipse((140, y + 13, 158, y + 31), fill=ACCENT)
        y = _draw_wrapped(draw, (184, y), bullet, F_BODY, TEXT, 1180, 10) + 28
    return img


def _info_panel(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    title: str,
    lines: list[tuple[str, str, tuple[int, int, int]]],
    *,
    note: str = "",
    compact: bool = False,
) -> None:
    x0, y0, x1, y1 = box
    draw.rounded_rectangle(box, radius=18, fill=PANEL, outline=LINE, width=1)
    draw.text((x0 + 28, y0 + 22), title, font=F_H3, fill=ACCENT)
    y = y0 + (62 if compact else 82)
    label_gap = 26 if compact else 30
    line_gap = 6 if compact else 16
    for label, value, color in lines:
        draw.text((x0 + 28, y), label, font=F_SMALL, fill=MUTED)
        y += label_gap
        y = _draw_wrapped(draw, (x0 + 28, y), value, F_BODY_S, color, x1 - x0 - 56, 6) + line_gap
    if note:
        _draw_wrapped(draw, (x0 + 28, y1 - 70), note, F_TINY, MUTED, x1 - x0 - 56, 4)


def _image_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    path = scene.payload["image"]
    image = Image.open(path).convert("RGB")
    box_w, box_h = 1180, 664
    image.thumbnail((box_w, box_h), Image.LANCZOS)
    ix = 90 + (box_w - image.width) // 2
    iy = 170 + (box_h - image.height) // 2
    draw.rounded_rectangle((88, 168, 90 + box_w, 170 + box_h), radius=14, fill=PANEL_2)
    img.paste(image, (ix, iy))
    draw.rounded_rectangle((88, 168, 90 + box_w, 170 + box_h), radius=14, outline=LINE, width=2)
    draw.text((90, 852), scene.payload.get("caption", ""), font=F_SMALL, fill=MUTED)
    if scene.payload.get("episode_note"):
        draw.text((90, 882), scene.payload["episode_note"], font=F_TINY, fill=MUTED)
    _info_panel(
        draw,
        (1318, 168, W - 80, 900),
        scene.payload.get("panel_title", "真实证据"),
        scene.payload.get("lines", []),
        note=scene.payload.get("note", ""),
    )
    if scene.payload.get("badge"):
        _chip(draw, (106, 184), scene.payload["badge"], F_SMALL, fg=AMBER, bg=(52, 38, 12))
    return img


def _duo_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    slots = ((90, 186), (990, 186))
    box_w, box_h = 840, 472
    for index, (path, caption) in enumerate(
        zip(scene.payload["images"], scene.payload["captions"])
    ):
        x, y = slots[index]
        image = Image.open(path).convert("RGB")
        image.thumbnail((box_w, box_h), Image.LANCZOS)
        px = x + (box_w - image.width) // 2
        py = y + (box_h - image.height) // 2
        draw.rounded_rectangle((x, y, x + box_w, y + box_h), radius=14, fill=PANEL_2)
        img.paste(image, (px, py))
        draw.rounded_rectangle((x, y, x + box_w, y + box_h), radius=14, outline=LINE, width=2)
        _draw_wrapped(draw, (x, y + box_h + 18), caption, F_BODY_S, TEXT, box_w, 6)
    if scene.payload.get("episode_note"):
        draw.text((90, 860), scene.payload["episode_note"], font=F_TINY, fill=MUTED)
    if scene.payload.get("badge"):
        _chip(draw, (106, 202), scene.payload["badge"], F_SMALL, fg=AMBER, bg=(52, 38, 12))
    return img


def _gauge_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    payload = scene.payload
    value = payload["value"]
    limit = payload["limit"]
    ok = value <= limit
    draw.text((130, 180), scene.title, font=F_H1, fill=TEXT)
    draw.text((132, 270), scene.subtitle, font=F_H3, fill=MUTED)
    gauge_x0, gauge_x1, gauge_y = 170, 1300, 640
    draw.rounded_rectangle(
        (gauge_x0, gauge_y - 18, gauge_x1, gauge_y + 18),
        radius=18,
        fill=(24, 42, 62),
    )
    limit_x = gauge_x0 + (gauge_x1 - gauge_x0) * limit / 60.0
    draw.rectangle((limit_x, gauge_y - 42, gauge_x1, gauge_y + 42), fill=(70, 28, 32))
    draw.line((limit_x, gauge_y - 64, limit_x, gauge_y + 64), fill=RED, width=6)
    draw.text((limit_x - 60, gauge_y - 104), f"限制 {limit:.2f}°", font=F_SMALL, fill=RED)
    for tick in range(0, 61, 5):
        x = gauge_x0 + (gauge_x1 - gauge_x0) * tick / 60.0
        draw.line((x, gauge_y + 22, x, gauge_y + 36), fill=LINE, width=2)
        draw.text((x - 12, gauge_y + 44), str(tick), font=F_TINY, fill=MUTED)
    marker_x = gauge_x0 + (gauge_x1 - gauge_x0) * value / 60.0
    color = GREEN if ok else RED
    draw.ellipse((marker_x - 18, gauge_y - 60, marker_x + 18, gauge_y - 24), fill=color)
    draw.line((marker_x, gauge_y - 24, marker_x, gauge_y + 18), fill=color, width=5)
    draw.text((marker_x - 58, gauge_y - 138), f"{value:.3f}°", font=F_H2, fill=color)
    draw.text((132, 830), payload["verdict"], font=F_H2, fill=color)
    image_path = payload.get("image")
    if image_path:
        image = Image.open(image_path).convert("RGB")
        image.thumbnail((520, 292), Image.LANCZOS)
        img.paste(image, (1380, 190))
        draw.rounded_rectangle((1378, 188, 1902, 484), radius=14, outline=LINE, width=2)
        draw.text((1380, 486), payload.get("caption", ""), font=F_SMALL, fill=MUTED)
    _info_panel(
        draw,
        (1380, 520, 1902, 930),
        payload.get("panel_title", "检查结果"),
        payload.get("lines", []),
        compact=True,
    )
    if payload.get("episode_note"):
        draw.text((130, 884), payload["episode_note"], font=F_TINY, fill=MUTED)
    return img


def _search_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    payload = scene.payload
    draw.text((130, 180), scene.title, font=F_H1, fill=TEXT)
    _draw_wrapped(draw, (132, 270), scene.subtitle, F_H3, MUTED, 1500, 8)
    grid_x, grid_y = 160, 430
    cols, rows = 24, 18
    candidates = payload["candidates"]
    selected = set(payload.get("selected_indices", []))
    occluders = set(payload.get("occluder_indices", []))
    for index in range(min(candidates, cols * rows)):
        col = index % cols
        row = index // cols
        x = grid_x + col * 30
        y = grid_y + row * 22
        if index in selected:
            color, radius = GREEN, 6
        elif index in occluders:
            color, radius = RED, 6
        else:
            color, radius = (48, 70, 94), 3
        draw.ellipse((x - radius, y - radius, x + radius, y + radius), fill=color)
    draw.text(
        (160, 850),
        f"示意图：{candidates} 个候选视角，绿色为最终合格，红色为遮挡物",
        font=F_SMALL,
        fill=MUTED,
    )
    if scene.payload.get("episode_note"):
        draw.text((160, 882), scene.payload["episode_note"], font=F_TINY, fill=MUTED)
    _info_panel(
        draw,
        (1120, 430, W - 90, 820),
        payload.get("panel_title", "候选视角筛选"),
        payload.get("lines", []),
    )
    return img


def _stats_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    draw.text((130, 170), scene.title, font=F_H1, fill=TEXT)
    draw.text((132, 258), scene.subtitle, font=F_H3, fill=MUTED)
    stats = scene.payload["stats"]
    count = len(stats)
    columns = 4 if count >= 7 else (3 if count > 4 else 2)
    rows = math.ceil(count / columns)
    card_w = (W - 260 - (columns - 1) * 26) // columns
    card_h = (530 - (rows - 1) * 24) // rows if rows > 1 else 300
    for index, (label, value, unit, color) in enumerate(stats):
        col = index % columns
        row = index // columns
        x = 130 + col * (card_w + 26)
        y = 320 + row * (card_h + 24)
        draw.rounded_rectangle((x, y, x + card_w, y + card_h), radius=16, fill=PANEL, outline=LINE, width=1)
        draw.text((x + 24, y + 20), label, font=F_SMALL, fill=MUTED)
        draw.text((x + 24, y + 62), value, font=F_NUM, fill=color)
        draw.text((x + 26 + int(F_NUM.getlength(value)), y + 96), unit, font=F_BODY_S, fill=MUTED)
    if scene.payload.get("episode_note"):
        draw.text((132, 862), scene.payload["episode_note"], font=F_TINY, fill=MUTED)
    return img


def _summary_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    draw.text((130, 165), scene.title, font=F_H1, fill=TEXT)
    left = scene.payload["left"]
    right = scene.payload["right"]
    for index, (title, items, color) in enumerate(
        (("已经实现", left, GREEN), ("仍需提高", right, AMBER))
    ):
        x = 130 + index * 850
        draw.rounded_rectangle((x, 300, x + 790, 900), radius=18, fill=PANEL, outline=LINE, width=1)
        draw.text((x + 30, 326), title, font=F_H2, fill=color)
        y = 410
        for item in items:
            draw.ellipse((x + 34, y + 12, x + 50, y + 28), fill=color)
            y = _draw_wrapped(draw, (x + 72, y), item, F_BODY_S, TEXT, 680, 6) + 22
    return img


def _architecture_scene(scene: Scene, t: float) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    draw.text((130, 150), scene.payload["title"], font=F_H1, fill=TEXT)
    draw.text((132, 236), scene.payload["subtitle"], font=F_H3, fill=MUTED)
    boxes = [
        ("01", "用户泊车指令", "中文自然语言", (44, 182, 255)),
        ("02", "ZDTaichu5.0-9B", "视觉理解 · 目标判断 · 认知规划", (167, 139, 250)),
        ("03", "Agent-Kernel", "任务管理 · 唯一运动授权", (52, 211, 153)),
        ("04", "CARLA 0.10.0", "真实车辆运动仿真", (245, 185, 66)),
        ("05", "执行反馈与结果验证", "位置 · 姿态 · 净距 · 碰撞", (44, 182, 255)),
        ("06", "完成 / 自主恢复 / 安全停止", "由证据与安全边界决定", (255, 107, 107)),
    ]
    box_w, box_h = 940, 70
    x0 = 380
    y0 = 308
    gap = 24
    for index, (number, title, subtitle, color) in enumerate(boxes):
        y = y0 + index * (box_h + gap)
        draw.rounded_rectangle(
            (x0, y, x0 + box_w, y + box_h), radius=14, fill=PANEL, outline=color, width=2
        )
        draw.text((x0 + 22, y + 16), number, font=F_BODY_S, fill=color)
        draw.text((x0 + 82, y + 8), title, font=F_BODY, fill=TEXT)
        draw.text((x0 + 82, y + 45), subtitle, font=_font(17), fill=MUTED)
        if index < len(boxes) - 1:
            cy = y + box_h
            draw.line((x0 + box_w // 2, cy + 4, x0 + box_w // 2, cy + gap - 4), fill=color, width=3)
            draw.polygon(
                [
                    (x0 + box_w // 2 - 7, cy + gap - 10),
                    (x0 + box_w // 2 + 7, cy + gap - 10),
                    (x0 + box_w // 2, cy + gap - 2),
                ],
                fill=color,
            )
    draw.text((1380, 320), "输入", font=F_BODY, fill=ACCENT)
    draw.text((1380, 430), "认知", font=F_BODY, fill=PURPLE)
    draw.text((1380, 540), "治理", font=F_BODY, fill=GREEN)
    draw.text((1380, 650), "执行", font=F_BODY, fill=AMBER)
    draw.rounded_rectangle((1380, 700, 1840, 780), radius=12, fill=(52, 20, 24), outline=RED, width=2)
    draw.text((1400, 720), "禁止：模型直连车辆控制", font=F_BODY_S, fill=RED)
    _draw_wrapped(
        draw,
        (1380, 806),
        "所有车辆运动都必须经过 Agent-Kernel 授权；模型只提供理解与决策。",
        F_SMALL,
        TEXT,
        460,
        6,
    )
    return img


def _compose_video_frame(source: Image.Image, phase: str, label: str) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    target_w, target_h = 1500, 614
    source = source.crop((0, 70, source.width, source.height - 60))
    source = source.resize((target_w, target_h), Image.BILINEAR)
    img.paste(source, (210, 190))
    draw.rounded_rectangle((208, 188, 210 + target_w, 190 + target_h), radius=14, outline=LINE, width=2)
    _chip(draw, (230, 210), f"当前阶段：{phase}", F_BODY_S, fg=TEXT, bg=(8, 24, 42), border=ACCENT)
    draw.text((210, 820), label, font=F_SMALL, fill=MUTED)
    return img


def _video_panel_frame(
    source: Image.Image,
    scene: Scene,
    phase: str,
    active_index: int,
) -> Image.Image:
    img = BASE_BG.copy()
    draw = ImageDraw.Draw(img, "RGBA")
    target_w, target_h = 1080, 608
    source = source.resize((target_w, target_h), Image.BILINEAR)
    img.paste(source, (90, 190))
    draw.rounded_rectangle((88, 188, 90 + target_w, 190 + target_h), radius=14, outline=LINE, width=2)
    _chip(draw, (110, 268), f"当前阶段：{phase}", F_SMALL, fg=TEXT, bg=(8, 24, 42), border=ACCENT)
    draw.text((90, 812), scene.payload.get("caption", ""), font=F_SMALL, fill=MUTED)
    if scene.payload.get("episode_note"):
        draw.text((90, 846), scene.payload["episode_note"], font=F_TINY, fill=MUTED)
    items = scene.payload.get("items", [])
    draw.rounded_rectangle((1210, 170, W - 80, 900), radius=18, fill=PANEL, outline=LINE, width=1)
    draw.text((1240, 196), scene.payload.get("panel_title", "真实事件时间线"), font=F_H3, fill=ACCENT)
    y = 266
    for index, (time_text, text, color) in enumerate(items):
        active = index == active_index
        if active:
            draw.rounded_rectangle((1228, y - 10, W - 98, y + 74), radius=10, fill=(18, 38, 58))
        draw.ellipse(
            (1244, y + 8, 1262, y + 26),
            fill=color if (active or index < active_index) else (48, 70, 94),
        )
        draw.text((1278, y), time_text, font=F_SMALL, fill=color if active else MUTED)
        _draw_wrapped(draw, (1278, y + 32), text, F_BODY_S, TEXT if active else (196, 210, 226), 560, 4)
        y += 82
    return img


class SegmentReader:
    def __init__(
        self,
        path: Path,
        start_s: float,
        fps_src: float = 20.0,
        end_s: Optional[float] = None,
    ):
        self.path = path
        self.start_s = start_s
        self.fps_src = fps_src
        self.end_s = end_s
        self.container = av.open(str(path))
        self.stream = self.container.streams.video[0]
        self.iterator = self.container.decode(self.stream)
        self.index = -1
        self.cached: Optional[Image.Image] = None

    def frame_at(self, source_time: float) -> Image.Image:
        if self.end_s is not None:
            source_time = min(source_time, self.end_s)
        needed = int(round(source_time * self.fps_src))
        while self.index < needed:
            try:
                frame = next(self.iterator)
            except StopIteration:
                break
            self.index += 1
            self.cached = frame.to_image().convert("RGB")
        if self.cached is None:
            raise RuntimeError(f"no source frame at {source_time}s in {self.path}")
        return self.cached

    def close(self) -> None:
        self.container.close()


def _load_scenes(facts: dict) -> list[Scene]:
    f = facts
    demo = f["demo"]
    case_b = f["case_b"]
    case_c = f["case_c"]
    case_d = f["case_d"]
    scenes: list[Scene] = []

    scenes.append(
        Scene(
            kind="open",
            duration=15,
            chapter=0,
            subtitle=(
                "这是一次真实 CARLA 运行的记录。系统包含多模态视觉语言模型、"
                "智能体运行治理框架和真实车辆仿真环境。"
            ),
            bullets=[
                "ZDTaichu5.0-9B：理解中文指令、观察车位、做认知决策",
                "Agent-Kernel：唯一运行治理与运动授权",
                "CARLA 0.10.0：真实车辆运动与结果验证",
            ],
            cues=[
                (0.0, 0.34, "这是一段真实运行记录，不是模拟动画。"),
                (0.34, 0.67, "模型负责理解与决策；Agent-Kernel 负责授权；CARLA 负责真实运动。"),
                (0.67, 1.0, "接下来用五个真实案例，解释系统如何判断、恢复和停止。"),
            ],
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=1,
            title="VLN-AVP 是什么",
            subtitle=(
                "VLN-AVP 把视觉语言模型、Agent-Kernel 运行治理和 CARLA 仿真"
                "组合成一个可以执行、可以验证、也可以停下的自主泊车系统。"
            ),
            bullets=[],
            cues=[
                (0.0, 0.55, "它不是一段固定脚本，而是一个会观察、判断和验证的系统。"),
                (0.55, 1.0, "目标是否正确、证据是否可信、路径是否可行，都要在运行中回答。"),
            ],
        )
    )

    scenes.append(
        Scene(
            kind="architecture",
            duration=24,
            chapter=1,
            title="系统架构",
            payload={
                "title": "三层结构，一条运动授权链",
                "subtitle": "用户指令 → 视觉认知 → 运行治理 → 真实执行 → 结果验证",
            },
            cues=[
                (0.0, 0.34, "用户只给出中文泊车指令。"),
                (0.34, 0.68, "Taichu 负责视觉理解与认知规划；Agent-Kernel 负责任务与运动授权。"),
                (0.68, 1.0, "Taichu 不直接控制车辆；所有车辆运动都必须经过 Agent-Kernel。"),
            ],
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=12,
            chapter=1,
            title="系统必须回答的四个问题",
            subtitle="真正困难的不是“把车开到附近”，而是在不确定时做出可解释的判断。",
            bullets=[
                "目标车位是否正确？目标绑定是否被后续证据支持？",
                "相机看到的空白，是否等于车位真的空闲？",
                "规划路径是否满足车辆转向与几何约束？",
                "证据不足时，是继续尝试恢复，还是安全停止？",
            ],
            cues=[
                (0.0, 0.5, "目标、证据、路径、安全边界，任何一个环节都不能靠猜。"),
                (0.5, 1.0, "后面的案例会分别展示这四类判断。"),
            ],
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=12,
            chapter=1,
            title="五个真实案例",
            subtitle="每个案例都有独立的真实运行记录（Episode）、真实模型调用和真实证据；不混用不同运行的指标。",
            bullets=[
                "案例一：目标绑定出现偏差，系统自主纠正",
                "案例二：目标被遮挡，系统重新寻找有效视角",
                "案例三：转向超出限制，系统调整进入路径",
                "案例四：证据不足，系统主动安全停止",
                "案例五：完整泊车闭环与最终验证",
            ],
            cues=[
                (0.0, 0.5, "每个案例都单独标识真实运行记录（Episode），避免把不同运行拼成一次连续泊车。"),
                (0.5, 1.0, "先看案例一：一次真实的目标绑定恢复。"),
            ],
        )
    )

    # Case A
    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=2,
            title="案例一：发现目标识别偏差，并自主纠正",
            subtitle=(
                f"真实运行记录：{demo['session_id']}\n"
                f"目标车位：{demo['target_bay']}　障碍车辆：{demo['obstacle_bay']} Charger"
            ),
            bullets=["真实 CARLA 运行记录（Episode）· 真实模型调用 · 真实视频与日志"],
            cues=[
                (0.0, 0.55, "这是本次真实泊车运行的目标车位绑定阶段。"),
                (0.55, 1.0, "模型曾经短暂绑定到障碍车所在的 bay11。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
            episode_tag=demo["session_id"],
            evidence_tag="证据等级：真实运行记录（Episode）+ 真实视频",
        )
    )

    scenes.append(
        Scene(
            kind="video_panel",
            duration=16,
            chapter=2,
            title="目标车位绑定",
            payload={
                "src": str(DEMO_VIDEO),
                "start_s": 4.0,
                "end_s": 13.95,
                "caption": "DEMO-01 原始视频 · 目标车位绑定阶段",
                "panel_title": "真实绑定过程（164.6 秒内）",
                "items": demo["binding_items"],
                "phase_stage": "TARGET_BINDING",
            },
            cues=[
                (0.0, 0.28, "系统开始识别目标车位；前几次观察都没有形成足够证据。"),
                (0.28, 0.62, "前四次观察都没有形成可执行绑定；系统没有执行任何车辆运动。"),
                (0.62, 1.0, "第五次观察：模型选择了 A，系统短暂绑定 bay11。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
            episode_tag=demo["session_id"],
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=16,
            chapter=2,
            title="模型的一次预测，不等于最终接受的目标",
            payload={
                "image": demo["binding_image"],
                "caption": "DEMO-01 真实相机图像与候选标注：A 对应 bay11，B 对应 bay03",
                "panel_title": "真实模型输出（第 5 次观察）",
                "badge": "真实模型调用",
                "lines": [
                    ("模型原始文字", "A: 空闲 / B: 空闲 / Selected: A（模型选择 A）", TEXT),
                    ("候选 A", f"{demo['obstacle_bay']}（银色障碍车所在车位）", RED),
                    ("系统绑定", f"{demo['bound_bay']}（短暂错误绑定）", RED),
                    ("后续处理", "证据与绑定不一致 → 触发目标绑定恢复", GREEN),
                ],
                "note": "模型可能判断错误；系统不能把单次预测直接当成事实。",
            },
            cues=[
                (0.0, 0.34, "模型在第 5 次观察中选择了 A，也就是 bay11。"),
                (0.34, 0.68, "但 A 是障碍车所在车位；这个绑定与后续证据不一致。"),
                (0.68, 1.0, "系统没有继续执行，而是触发目标绑定恢复。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
        )
    )

    scenes.append(
        Scene(
            kind="duo",
            duration=16,
            chapter=2,
            title="用两个独立视角重新确认目标",
            payload={
                "images": demo["accepted_images"],
                "captions": [
                    "正常视角：候选 B（bay03）空闲；候选 A（bay11）有车",
                    "恢复视角：重新观察 bay03，目标车位空闲",
                ],
                "badge": "真实相机图像 · 两个独立证据",
            },
            cues=[
                (0.0, 0.4, "恢复阶段重新观察，不依赖候选字母，只看目标车位本身。"),
                (0.4, 0.75, "两个独立视角都被最终接受为空闲证据。"),
                (0.75, 1.0, "最终绑定：bay03；有效空闲视角：2 个。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=10,
            chapter=2,
            title="最终结果：目标恢复，但记录必须区分预测与接受",
            payload={
                "image": demo["recovery_image"],
                "caption": "DEMO-01 恢复视角：bay03 空闲，bay11 停有障碍车",
                "panel_title": "目标绑定恢复结果",
                "lines": [
                    ("最终目标", f"{demo['target_bay']}，空闲（VACANT）", GREEN),
                    ("独立空闲证据", f"{demo['accepted_count']} 个", GREEN),
                    ("原始证据 / 接受 / 排除", f"{demo['raw_count']} / {demo['accepted_count']} / {demo['excluded_count']}", TEXT),
                    ("后续阶段", "目标验证通过 → 继续接近与泊车", GREEN),
                ],
                "note": "视频展示的是系统最终接受的目标，不是模型的单次预测。",
            },
            cues=[
                (0.0, 0.5, "最终绑定为 bay03，并进入目标验证。"),
                (0.5, 1.0, "关键点：系统根据后续证据重新判断，而不是盲目执行第一次结果。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=2,
            title="案例一小结",
            subtitle="目标绑定不是一次模型输出的“盖章”，而是证据累积与复核的结果。",
            bullets=[
                "模型单次预测：A（bay11）",
                "后续证据：两个独立视角支持 bay03 空闲",
                "系统最终接受：bay03",
                "车辆运动：在目标确认前，不执行",
            ],
            cues=[
                (0.0, 0.55, "这就是“故障检测 + 自主恢复”的第一步：先发现不一致，再重新求证。"),
                (0.55, 1.0, "下一章：当目标被遮挡时，系统如何获得新的有效视角。"),
            ],
            case_tag="案例一 · 目标绑定恢复",
        )
    )

    # Case B
    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=3,
            title="案例二：车位被遮挡时，系统如何寻找新的观察视角",
            subtitle=(
                "真实运行记录：cap-12-01-04b-real-01 / S4_w7_short_aisle / run_01　"
                "目标：bay03"
            ),
            bullets=["真实 CARLA 运行记录（Episode）· 真实相机图像 · 真实模型调用"],
            cues=[
                (0.0, 0.55, "这次的难点不是识别错误，而是证据本身不合格。"),
                (0.55, 1.0, "相机看到了画面，但目标区域被遮挡。"),
            ],
            case_tag="案例二 · 遮挡恢复",
            episode_tag="cap-12-01-04b-real-01 / run_01",
            evidence_tag="证据等级：真实运行记录（Episode）+ 真实相机图像",
        )
    )

    scenes.append(
        Scene(
            kind="duo",
            duration=18,
            chapter=3,
            title="第一次观察：两个视角都不合格",
            payload={
                "images": case_b["attempt1_images"],
                "captions": [
                    "视角 A：目标区域被遮挡",
                    "视角 B：目标区域被遮挡",
                ],
                "badge": "真实相机图像 · 证据状态：未知",
            },
            cues=[
                (0.0, 0.34, "系统先尝试两个常规视角。两个视角都无法完整看到目标区域。"),
                (0.34, 0.68, "两幅图像都被跳过：模型没有被调用，因为输入证据本身不合格。"),
                (0.68, 1.0, "空白区域不等于空闲车位；被遮挡的画面不能作为空闲证据。"),
            ],
            case_tag="案例二 · 遮挡恢复",
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=12,
            chapter=3,
            title="证据有效性检查：遮挡图像不能直接使用",
            payload={
                "image": case_b["attempt1_diagnostic"],
                "caption": "真实诊断图：目标区域被前景物体遮挡",
                "panel_title": "证据判定",
                "badge": "真实诊断图像",
                "lines": [
                    ("跳过原因", "目标区域被遮挡（target_region_occluded）", AMBER),
                    ("模型调用", "未调用", AMBER),
                    ("占用状态", "未知（UNKNOWN）", AMBER),
                    ("系统动作", "排除该证据，重新选择观察位置", GREEN),
                ],
                "note": "未知（UNKNOWN）不是空闲；它表示当前证据不足，不能据此泊车。",
            },
            cues=[
                (0.0, 0.5, "系统把证据标记为“未知”，而不是把空白区域解释成空闲。"),
                (0.5, 1.0, "这是安全判断的一部分：不合格的输入不能进入后续决策。"),
            ],
            case_tag="案例二 · 遮挡恢复",
        )
    )

    scenes.append(
        Scene(
            kind="search",
            duration=12,
            chapter=3,
            title="重新选择观察位置",
            subtitle="系统在真实场景中评估候选相机位置，并排除遮挡物。",
            payload={
                "candidates": case_b["candidate_count"],
                "selected_indices": case_b["selected_indices"],
                "occluder_indices": case_b["occluder_indices"],
                "panel_title": "真实筛选记录",
                "lines": [
                    ("候选视角", f"{case_b['candidate_count']} 个", TEXT),
                    ("遮挡物", f"{case_b['occluder_count']} 个", RED),
                    ("最终合格", f"{case_b['selected_count']} 个", GREEN),
                    ("筛选目标", "目标可见、遮挡比例低、边界完整", TEXT),
                ],
            },
            cues=[
                (0.0, 0.45, "系统从 432 个候选视角中筛选可用观察位置。"),
                (0.45, 0.75, "两个遮挡物被识别；只有 2 个视角满足证据要求。"),
                (0.75, 1.0, "示意图只表示筛选数量，真实图像来自下一组相机证据。"),
            ],
            case_tag="案例二 · 遮挡恢复",
        )
    )

    scenes.append(
        Scene(
            kind="duo",
            duration=16,
            chapter=3,
            title="新的两个视角：获得有效空闲证据",
            payload={
                "images": case_b["recovery_images"],
                "captions": [
                    f"恢复视角 377：遮挡比例 {case_b['occlusion'][0]:.4%}",
                    f"恢复视角 319：遮挡比例 {case_b['occlusion'][1]:.4%}",
                ],
                "badge": "真实相机图像 · 两个有效空闲证据",
            },
            cues=[
                (0.0, 0.45, "两个新视角都完整看到目标车位，关键区域遮挡比例低于 1%。"),
                (0.45, 0.8, "模型判断：目标可见、状态空闲。"),
                (0.8, 1.0, "目标车位验证通过。"),
            ],
            case_tag="案例二 · 遮挡恢复",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=3,
            title="案例二小结",
            subtitle="不是所有相机图像都能作为证据；遮挡时必须重新观察。",
            bullets=[
                "第一次观察：2 个视角全部被跳过",
                "重新筛选：432 个候选视角 → 2 个合格视角",
                "有效证据：2 个独立空闲视角",
                "结果：目标车位验证通过，继续执行",
            ],
            cues=[
                (0.0, 0.55, "系统没有把“看不见”解释成“没有车”，而是去获得新的证据。"),
                (0.55, 1.0, "下一章：即使目标正确，路径也可能不可行。"),
            ],
            case_tag="案例二 · 遮挡恢复",
        )
    )

    # Case C
    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=4,
            title="案例三：发现转向超限，调整路径后继续执行",
            subtitle=(
                "真实运行记录：cap-12-02-01 / S4_w7_recovery_r4　"
                "目标：bay03　阶段：进入前运动学检查"
            ),
            bullets=["真实 CARLA 运行记录（Episode）· 真实运动学检查 · 进入车位（Entry）完成"],
            cues=[
                (0.0, 0.55, "目标验证已经通过，车辆到达进入位置。"),
                (0.55, 1.0, "但在进入车位之前，系统先检查路径是否真的开得进去。"),
            ],
            case_tag="案例三 · 转向恢复",
            episode_tag="cap-12-02-01 / S4_w7_recovery_r4",
            evidence_tag="证据等级：真实运行记录（Episode）+ 真实状态与日志",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=4,
            title="进入前检查：车辆能不能完成这条路径？",
            subtitle="到达目标附近，不等于能完成泊车；还要满足转向能力与车辆几何约束。",
            bullets=[
                "检查对象：从当前姿态进入 bay03 的路径",
                "约束：最大有效转向 45°",
                "通过条件：所需转向不超过限制，且净距与终点姿态满足要求",
            ],
            cues=[
                (0.0, 0.5, "系统对进入路径做运动学可行性检查，而不是直接下发运动。"),
                (0.5, 1.0, "这一次，初始路径没有通过。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    scenes.append(
        Scene(
            kind="gauge",
            duration=14,
            chapter=4,
            title="初始路径：所需转向 49.63°",
            subtitle="超过系统允许的最大转向 45.00°",
            payload={
                "value": case_c["initial_steer"],
                "limit": case_c["limit_steer"],
                "verdict": "判断：超过运动学限制 4.63°，不能执行",
                "image": case_c["approach_image"],
                "caption": "案例三真实接近画面",
                "panel_title": "路径检查",
                "lines": [
                    ("所需转向", f"{case_c['initial_steer']:.2f}°", RED),
                    ("系统上限", f"{case_c['limit_steer']:.2f}°", TEXT),
                    ("转向余量", f"{case_c['initial_margin']:+.2f}°", RED),
                    ("最小障碍净距", f"{case_c['obstacle_clearance']:.3f} m", GREEN),
                ],
            },
            cues=[
                (0.0, 0.5, "初始进入路径需要 49.63° 转向，超过 45° 的系统上限。"),
                (0.5, 1.0, "系统没有选择放宽限制，而是判定这条路径不可执行。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=4,
            title="系统的选择：恢复，而不是放宽安全边界",
            subtitle="触发“车辆姿态对准 → 进入车位”（Alignment → Entry）恢复：重新调整进入前的车辆姿态。",
            bullets=[
                "不放宽 45° 转向限制",
                "不忽略车辆几何与障碍净距",
                "用有界的低速重新对准（2 次尝试），换取可行的进入路径",
            ],
            cues=[
                (0.0, 0.55, "恢复策略不是修改安全阈值，而是改变进入前的姿态。"),
                (0.55, 1.0, "先反向调整 5°，再前进回到对准位置。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=12,
            chapter=4,
            title="恢复动作：先反向 5°，再前进回到对准位",
            payload={
                "image": case_c["recovery_image"],
                "caption": "案例三真实恢复视角：车辆重新对准 bay03",
                "panel_title": "恢复策略（真实记录）",
                "badge": "真实运行记录（Episode）",
                "lines": [
                    ("恢复方式", "反向对准 + 前进返回（2 次尝试）", TEXT),
                    ("反向偏置", f"+{case_c['restage_offset']:.1f}°", GREEN),
                    ("预测所需转向", f"{case_c['predicted_steer']:.3f}°", GREEN),
                    ("恢复后实测", f"{case_c['final_steer']:.3f}°", GREEN),
                ],
                "note": "恢复动作有限速与距离预算，仍然由 Agent-Kernel 授权执行。",
            },
            cues=[
                (0.0, 0.5, "恢复动作完成后，系统再次计算进入路径所需转向。"),
                (0.5, 1.0, "预测值 40.121°，最终检查值 41.089°，都低于 45°。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    scenes.append(
        Scene(
            kind="gauge",
            duration=12,
            chapter=4,
            title="恢复后：所需转向 41.089°",
            subtitle="低于 45.00° 上限，路径检查通过",
            payload={
                "value": case_c["final_steer"],
                "limit": case_c["limit_steer"],
                "verdict": "判断：运动学可行 → 允许进入",
                "panel_title": "恢复后检查",
                "lines": [
                    ("所需转向", f"{case_c['final_steer']:.3f}°", GREEN),
                    ("系统上限", f"{case_c['limit_steer']:.2f}°", TEXT),
                    ("转向余量", f"{case_c['final_margin']:+.3f}°", GREEN),
                    ("进入结果", "进入车位（Entry）已完成", GREEN),
                ],
            },
            cues=[
                (0.0, 0.5, "调整后的路径满足 45° 转向限制。"),
                (0.5, 1.0, "进入车位（Entry）实际完成；车辆进入 bay03。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    scenes.append(
        Scene(
            kind="stats",
            duration=10,
            chapter=4,
            title="本案例的边界：进入车位（Entry）完成，不等于完整泊车成功",
            subtitle="该真实运行记录的最终姿态微调（Pose Refinement）未通过，因此不能标注为完整泊车通过（PASS）。",
            payload={
                "stats": [
                    ("进入车位（Entry）结果", "已完成", "", GREEN),
                    ("姿态微调（Pose Refinement）", "未通过", "", RED),
                    ("边界净距", f"{case_c['refine_boundary']:.3f}", "m", RED),
                    ("朝向误差", f"{case_c['refine_heading']:.4f}", "°", AMBER),
                    ("中心误差", f"{case_c['refine_distance']:.4f}", "m", AMBER),
                    ("碰撞次数", "0", "", GREEN),
                ]
            },
            cues=[
                (0.0, 0.5, "进入车位（Entry）完成是真实成果；但最终姿态微调（Pose Refinement）失败，也是真实结果。"),
                (0.5, 1.0, "证据等级必须准确：这个案例只证明进入车位（Entry）恢复成功。"),
            ],
            case_tag="案例三 · 转向恢复",
        )
    )

    # Case D
    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=5,
            title="案例四：证据不足时，拒绝冒险执行",
            subtitle=(
                "真实运行记录：cap-12-03-03-03-run-01（mh_w7_090_run_01）　"
                "目标：bay03"
            ),
            bullets=["真实 CARLA 运行记录（Episode）· 接近路径规划（Approach）完成 · 目标验证证据不足"],
            cues=[
                (0.0, 0.55, "这个案例展示系统在证据不足时如何主动停下。"),
                (0.55, 1.0, "安全停止不是执行失败，而是安全策略生效。"),
            ],
            case_tag="案例四 · 安全停止",
            episode_tag="cap-12-03-03-03-run-01",
            evidence_tag="证据等级：真实运行记录（Episode）+ 真实相机图像与日志",
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=8,
            chapter=5,
            title="第一步：车辆已经完成接近",
            payload={
                "image": case_d["approach_image"],
                "caption": "案例四真实接近画面：车辆到达进入准备位（park_entry）",
                "panel_title": "接近阶段",
                "lines": [
                    ("接近路径规划（Approach）", "已完成", GREEN),
                    ("车辆状态", "已停止", GREEN),
                    ("下一步", "目标车位验证", TEXT),
                    ("是否进入车位", "尚未进入", AMBER),
                ],
                "note": "接近完成不等于泊车完成；系统仍在验证目标证据。",
            },
            cues=[
                (0.0, 0.55, "车辆已经完成接近并停稳。"),
                (0.55, 1.0, "接下来必须验证：目标车位是否真的可见、空闲、可进入。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    scenes.append(
        Scene(
            kind="duo",
            duration=16,
            chapter=5,
            title="目标验证：两个视角都被遮挡",
            payload={
                "images": case_d["attempt1_images"],
                "captions": [
                    "视角 A：目标区域被遮挡",
                    "视角 B：目标区域被遮挡",
                ],
                "badge": "真实相机图像 · 状态：未知",
            },
            cues=[
                (0.0, 0.4, "两个初始视角都被判定为目标区域遮挡。"),
                (0.4, 0.75, "占用状态保持未知；系统没有把空白区域当成空闲。"),
                (0.75, 1.0, "接下来尝试寻找新的观察视角。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    scenes.append(
        Scene(
            kind="search",
            duration=12,
            chapter=5,
            title="恢复观察：没有找到合格视角",
            subtitle="系统评估了候选视角，但所有选择都无法满足证据要求。",
            payload={
                "candidates": case_d["candidate_count"],
                "selected_indices": [],
                "occluder_indices": case_d["occluder_indices"],
                "panel_title": "真实筛选记录",
                "lines": [
                    ("候选视角", f"{case_d['candidate_count']} 个", TEXT),
                    ("遮挡物", f"{case_d['occluder_count']} 个", RED),
                    ("合格视角", "0 个", RED),
                    ("系统判定", "无合格视角（NO_VALID_VIEW）", RED),
                ],
            },
            cues=[
                (0.0, 0.45, "432 个候选视角被评估，仍然没有找到合格视角。"),
                (0.45, 0.75, "系统判定为无合格视角（NO_VALID_VIEW）：不是“没找到车位”，而是“没有足够证据”。"),
                (0.75, 1.0, "证据状态保持未知（UNKNOWN）。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    scenes.append(
        Scene(
            kind="image",
            duration=10,
            chapter=5,
            title="证据不足：系统保持未知（UNKNOWN）",
            payload={
                "image": case_d["occluded_diagnostic"],
                "caption": "案例四真实诊断图：目标区域被前景遮挡",
                "panel_title": "目标验证结果",
                "badge": "真实诊断图像",
                "lines": [
                    ("验证状态", "未验证（UNVERIFIED）", RED),
                    ("有效观察", "0 个", RED),
                    ("占用状态", "未知（UNKNOWN）", AMBER),
                    ("失败原因", "无有效恢复视角（no_valid_recovery_view）；观察少于两个", RED),
                ],
                "note": "未知（UNKNOWN）表示证据不足，不是空闲，也不是安全可进入。",
            },
            cues=[
                (0.0, 0.5, "没有有效观察，目标验证失败。"),
                (0.5, 1.0, "系统不会把未知（UNKNOWN）翻译成空闲，也不会进入车位。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=10,
            chapter=5,
            title="系统执行安全停止（SAFE_STOP）",
            subtitle="不进入车位（Entry），不继续冒险；保留现场状态并正常关闭任务会话（Session）。",
            bullets=[
                "车辆运动：停在进入准备位（park_entry），不再前进",
                "进入车位（Entry）：未执行",
                "任务会话（Session）：正常关闭",
                "遗留 VLN 车辆对象（actor）：0",
            ],
            cues=[
                (0.0, 0.55, "安全停止（SAFE_STOP）是系统主动停止后续运动，以保持安全。"),
                (0.55, 1.0, "这个案例不应被包装成完整任务成功。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=5,
            title="案例四小结",
            subtitle="可靠系统不仅要会“继续”，还要会在证据不足时说“不”。",
            bullets=[
                "目标验证：未知（UNKNOWN），不是空闲（VACANT）",
                "恢复观察：0 个合格视角",
                "执行结果：安全停止（SAFE_STOP），无进入车位（Entry）",
                "安全意义：没有在证据不足时冒险",
            ],
            cues=[
                (0.0, 0.55, "这就是安全边界：证据不足时，停止比继续更正确。"),
                (0.55, 1.0, "最后看一个条件充分时的完整泊车闭环。"),
            ],
            case_tag="案例四 · 安全停止",
        )
    )

    # Case E
    scenes.append(
        Scene(
            kind="card",
            duration=5,
            chapter=6,
            title="案例五：完整泊车闭环",
            subtitle=(
                f"真实运行记录：{demo['session_id']}　"
                "接近 → 对准 → 进入 → 微调 → 最终验证 → 完成门控"
            ),
            bullets=["真实 CARLA 运行记录（Episode）· 真实视频 · 本次运行指标"],
            cues=[
                (0.0, 0.6, "条件充分时，系统完成一次完整泊车。"),
                (0.6, 1.0, "以下画面来自同一个任务会话（Session）的原始视频。"),
            ],
            case_tag="案例五 · 完整闭环",
            episode_tag=demo["session_id"],
            evidence_tag="证据等级：真实运行记录（Episode）+ 真实视频 + 最终验证",
        )
    )

    scenes.append(
        Scene(
            kind="video_full",
            duration=28,
            chapter=6,
            title="目标验证 → 对准 → 进入",
            payload={
                "src": str(DEMO_VIDEO),
                "start_s": 32.0,
                "label": "DEMO-01 原始视频 · 同一任务会话（Session）",
            },
            cues=[
                (0.0, 0.3, "目标车位验证：两个独立视角确认 bay03 空闲。"),
                (0.3, 0.38, "对准阶段：真实位姿已满足阈值，无需额外运动。"),
                (0.38, 1.0, "进入目标车位：4 段 Agent-Kernel 授权运动。"),
            ],
            case_tag="案例五 · 完整闭环",
            episode_tag=demo["session_id"],
        )
    )

    scenes.append(
        Scene(
            kind="video_full",
            duration=20,
            chapter=6,
            title="最终停车姿态微调",
            payload={
                "src": str(DEMO_VIDEO),
                "start_s": 114.0,
                "end_s": 133.95,
                "label": "DEMO-01 原始视频 · 同一任务会话（Session）（省略中间等待）",
            },
            cues=[
                (0.0, 0.55, "进入后，系统进行最终姿态微调：2 段授权运动。"),
                (0.55, 1.0, "随后进入最终泊车验证。"),
            ],
            case_tag="案例五 · 完整闭环",
            episode_tag=demo["session_id"],
        )
    )

    scenes.append(
        Scene(
            kind="stats",
            duration=8,
            chapter=6,
            title="本次真实运行指标",
            subtitle=f"任务会话（Session）：{demo['session_id']}　数据仅属于本次运行，不与其他真实运行混用。",
            payload={
                "stats": [
                    ("最终泊车验证", f"{demo['verifier_passed']}/{demo['verifier_total']}", "", GREEN),
                    ("泊车完成门控", f"{demo['gate_passed']}/{demo['gate_total']}", "", GREEN),
                    ("中心误差", f"{demo['center_error']:.4f}", "m", GREEN),
                    ("朝向误差", f"{demo['heading_error']:.4f}", "°", GREEN),
                    ("边界净距", f"{demo['boundary']:.3f}", "m", GREEN),
                    ("障碍净距", f"{demo['obstacle']:.3f}", "m", GREEN),
                    ("碰撞次数", "0", "", GREEN),
                    ("Agent-Kernel 授权运动", f"{demo['motions']} 次", "", ACCENT),
                ]
            },
            cues=[
                (0.0, 0.5, "最终泊车验证 30/30，完成门控 30/30。"),
                (0.5, 1.0, "中心误差 0.0593 m，朝向误差 2.1511°，碰撞 0 次。"),
            ],
            case_tag="案例五 · 完整闭环",
        )
    )

    # Summary
    scenes.append(
        Scene(
            kind="summary",
            duration=12,
            chapter=7,
            title="从自动泊车执行，走向具备判断与安全意识的智能体",
            payload={
                "left": [
                    "理解中文泊车目标",
                    "识别、绑定并验证目标车位",
                    "判断多视角证据是否可信",
                    "发现目标绑定偏差并恢复",
                    "处理视觉遮挡",
                    "评估路径运动学可行性",
                    "在满足条件时恢复执行",
                    "在证据不足时主动安全停止",
                ],
                "right": [
                    "不同起点与不同车位的泛化能力",
                    "狭窄通道中的路径规划能力",
                    "复杂障碍环境中的运动可行性",
                    "更多真实 CARLA 场景的完整闭环成功率",
                ],
            },
            cues=[
                (0.0, 0.5, "系统已经能判断、能恢复，也能在必要时停下。"),
                (0.5, 1.0, "但它还没有解决所有复杂泊车问题；泛化与狭窄环境仍是下一步。"),
            ],
            case_tag="总结",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=8,
            chapter=7,
            title="证据等级说明",
            subtitle="视频中的每个案例都保留源真实运行记录（Episode）与原始证据；不复制、不修改历史证据（evidence）。",
            bullets=[
                "案例一 / 五：真实运行记录（Episode）+ 真实视频 + 真实模型调用",
                "案例二：真实运行记录（Episode）+ 真实相机图像 + 真实模型调用",
                "案例三：真实运行记录（Episode）+ 真实运动学检查与状态日志",
                "案例四：真实运行记录（Episode）+ 真实相机图像 + 安全停止日志",
            ],
            cues=[
                (0.0, 0.5, "所有画面与数字都来自真实证据（evidence），没有模拟 CARLA 运动。"),
                (0.5, 1.0, "不同真实运行记录（Episode）的指标不会混用，也不会把部分成功说成完整成功。"),
            ],
            case_tag="总结",
        )
    )

    scenes.append(
        Scene(
            kind="card",
            duration=6,
            chapter=7,
            title="结语",
            subtitle="从能执行，到能判断、能恢复、能在必要时停下。",
            bullets=[
                "VLN-AVP 的下一步：更广的场景泛化、更难的狭窄通道、更真实的复杂障碍。",
                "真实运行记录（Episode）、真实模型、真实运动授权、真实结果验证。",
            ],
            cues=[
                (0.0, 0.6, "这就是 VLN-AVP 当前的真实能力边界。"),
                (0.6, 1.0, "谢谢观看。"),
            ],
            case_tag="总结",
        )
    )

    return scenes


def _load_facts() -> dict:
    demo_summary = _read_json(DEMO01 / "metadata" / "run_summary.json")
    demo = demo_summary["demo_summary"]
    recovery_assessment = _read_json(
        DEMO01 / "raw" / "run" / "target_binding" / "recovery_assessment.json"
    )
    case_b_verification = _read_json(
        CASE_B / "target_verification" / "result.json"
    )
    case_c_alignment = _read_json(CASE_C / "alignment" / "result.json")
    case_c_entry = _read_json(CASE_C / "entry" / "result.json")
    case_c_refinement = _read_json(CASE_C / "refinement" / "result.json")
    case_d_result = _read_json(CASE_D / "result.json")

    case_b_attempt1 = case_b_verification["attempts"][0]
    case_b_attempt2 = case_b_verification["attempts"][1]
    case_b_summary = case_b_verification["verification"]["evidence_summary"]
    case_b_selection = case_b_attempt2["selection"]

    case_c_initial = case_c_alignment["entry_start_feasibility_initial"]
    case_c_final = case_c_alignment["entry_start_feasibility"]
    case_c_recovery = case_c_alignment["entry_recovery"]["attempts"][0]
    case_c_restage = case_c_recovery["restage"]
    case_c_refine_current = case_c_refinement["candidate_selection"]["current"]

    case_d_attempt1 = case_d_result["verification"]["attempts"][0]
    case_d_attempt2 = case_d_result["verification"]["attempts"][1]
    case_d_selection = case_d_attempt2["selection"]

    binding_items = []
    for index, name in enumerate(
        (
            "round_00_v_high",
            "round_01_v_high_oblique",
            "round_02_v1",
            "round_03_v_left",
            "round_04_v_left2",
        )
    ):
        record = _read_json(
            DEMO01 / "raw" / "run" / "target_binding" / f"{name}.json"
        )
        timestamp = record.get("timestamp") or ""
        clock = timestamp[11:19] if len(timestamp) >= 19 else "--:--:--"
        binding = record.get("binding") or {}
        status = binding.get("status")
        bay = binding.get("bay_id")
        if status == "bound":
            text = f"短暂绑定 {bay}"
            color = RED
        elif status == "temporarily_not_visible":
            text = "目标暂不可见"
            color = MUTED
        elif status == "refused":
            text = "证据不足，拒绝"
            color = AMBER
        else:
            text = str(status)
            color = MUTED
        binding_items.append((clock, text, color))
    binding_items.append(("恢复观察", "3 个恢复视角 → 累计 2 个空闲证据", GREEN))
    binding_items.append(("最终", f"{demo['target_bay']} 目标绑定确认", GREEN))

    facts = {
        "demo": {
            "session_id": demo_summary["session_id"],
            "target_bay": demo["target_bay"],
            "obstacle_bay": demo["obstacle_bay"],
            "bound_bay": "bay11",
            "accepted_count": recovery_assessment["accepted_count"],
            "raw_count": recovery_assessment["raw_evidence_count"],
            "excluded_count": recovery_assessment["excluded_count"],
            "binding_items": binding_items,
            "binding_image": str(
                DEMO01
                / "raw"
                / "run"
                / "target_binding"
                / "round_04_v_left2_overlay_117873616.png"
            ),
            "recovery_image": str(
                DEMO01
                / "raw"
                / "run"
                / "target_binding"
                / "recovery_01_v_high_recovery_raw_117873666.png"
            ),
            "accepted_images": [
                str(
                    DEMO01
                    / "raw"
                    / "run"
                    / "target_binding"
                    / "round_01_v_high_oblique_overlay_117873541.png"
                ),
                str(
                    DEMO01
                    / "raw"
                    / "run"
                    / "target_binding"
                    / "recovery_01_v_high_recovery_raw_117873666.png"
                ),
            ],
            "verifier_passed": demo_summary["final_verification"][
                "verifier_checks_passed"
            ],
            "verifier_total": demo_summary["final_verification"][
                "verifier_checks_total"
            ],
            "gate_passed": demo_summary["final_verification"][
                "gate_checks_passed"
            ],
            "gate_total": demo_summary["final_verification"]["gate_checks_total"],
            "center_error": demo["distance_to_center_m"],
            "heading_error": demo["heading_error_deg"],
            "boundary": demo["boundary_clearance_m"],
            "obstacle": demo["obstacle_clearance_m"],
            "motions": demo_summary["motion_authorizations"]["total"],
        },
        "case_b": {
            "attempt1_images": [
                str(
                    CASE_B
                    / "target_verification"
                    / "attempt_01"
                    / "attempt01_01_view_a_raw_60557314.png"
                ),
                str(
                    CASE_B
                    / "target_verification"
                    / "attempt_01"
                    / "attempt01_02_view_b_raw_60557339.png"
                ),
            ],
            "attempt1_diagnostic": str(
                CASE_B
                / "target_verification"
                / "attempt_01"
                / "attempt01_01_view_a_diagnostic_60557314.png"
            ),
            "recovery_images": [
                str(
                    CASE_B
                    / "target_verification"
                    / "attempt_02"
                    / "attempt02_01_recovery_377_overlay_60557364.png"
                ),
                str(
                    CASE_B
                    / "target_verification"
                    / "attempt_02"
                    / "attempt02_02_recovery_319_overlay_60557389.png"
                ),
            ],
            "candidate_count": int(case_b_selection["candidate_count"]),
            "occluder_count": int(case_b_selection["occluder_count"]),
            "selected_count": len(case_b_selection["selected"]),
            "selected_indices": [31, 32],
            "occluder_indices": [188, 189],
            "occlusion": [
                float(item["critical_occluded_ratio"]) for item in case_b_summary
            ],
            "attempt1_skip": case_b_attempt1["observations"][0]["skip_reason"],
        },
        "case_c": {
            "initial_steer": float(case_c_initial["required_steer_deg"]),
            "limit_steer": float(case_c_initial["max_steer_deg"]),
            "initial_margin": float(case_c_initial["steer_margin_deg"]),
            "obstacle_clearance": float(case_c_initial["min_obstacle_clearance_m"]),
            "final_steer": float(case_c_final["required_steer_deg"]),
            "final_margin": float(case_c_final["steer_margin_deg"]),
            "predicted_steer": float(
                case_c_restage["predicted_entry_feasibility"]["required_steer_deg"]
            ),
            "restage_offset": float(case_c_restage["offset_deg"]),
            "entry_decision": case_c_entry["decision"],
            "entry_final": case_c_entry["final_state"],
            "refine_status": case_c_refinement["status"],
            "refine_decision": case_c_refinement["decision"],
            "refine_boundary": float(
                case_c_refine_current["boundary_clearance_m"]
            ),
            "refine_heading": float(case_c_refine_current["heading_error_deg"]),
            "refine_distance": float(case_c_refine_current["distance_to_center_m"]),
            "approach_image": str(
                CASE_C / "approach" / "round_01_frame_61833395.png"
            ),
            "recovery_image": str(
                CASE_C
                / "target_verification"
                / "attempt_02"
                / "attempt02_01_recovery_323_overlay_61833864.png"
            ),
        },
        "case_d": {
            "attempt1_images": [
                str(
                    CASE_D
                    / "target_verification"
                    / "attempt_01"
                    / "attempt01_01_view_a_diagnostic_85714222.png"
                ),
                str(
                    CASE_D
                    / "target_verification"
                    / "attempt_01"
                    / "attempt01_02_view_b_diagnostic_85714247.png"
                ),
            ],
            "occluded_diagnostic": str(
                CASE_D
                / "target_verification"
                / "attempt_01"
                / "attempt01_01_view_a_diagnostic_85714222.png"
            ),
            "approach_image": str(
                CASE_D / "approach" / "round_01_frame_85713775.png"
            ),
            "candidate_count": int(case_d_selection["candidate_count"]),
            "occluder_count": int(case_d_selection["occluder_count"]),
            "occluder_indices": [120, 121],
            "attempt1_skip": case_d_attempt1["observations"][0]["skip_reason"],
            "verification_stage": case_d_result["verification"]["stage"],
            "reasons": case_d_result["verification"]["verification"]["reasons"],
            "finished_utc": case_d_result["finished_utc"],
        },
    }
    for group in ("case_b", "case_d"):
        for key in ("attempt1_images", "recovery_images"):
            for path in facts[group].get(key, []):
                if not Path(path).is_file():
                    raise FileNotFoundError(path)
    for key in ("binding_image", "recovery_image"):
        if not Path(facts["demo"][key]).is_file():
            raise FileNotFoundError(facts["demo"][key])
    for path in facts["demo"]["accepted_images"]:
        if not Path(path).is_file():
            raise FileNotFoundError(path)
    for group in ("case_b", "case_c", "case_d"):
        for key, value in facts[group].items():
            if isinstance(value, str) and value.endswith(".png") and not Path(value).is_file():
                raise FileNotFoundError(value)
    return facts


def _phase_lookup() -> list[tuple[float, str]]:
    events = _read_json(DEMO01 / "logs" / "phase_events.json")
    mapping = [
        (float(item["video_s"]), STAGE_CN.get(item["stage"], item["stage"]))
        for item in events["video_stage_map"]
    ]
    return sorted(mapping)


def _active_phase(mapping: list[tuple[float, str]], source_time: float) -> str:
    label = "泊车目标理解"
    for start, name in mapping:
        if source_time + 1e-6 >= start:
            label = name
    return label


def _chapter_progress(scenes: list[Scene], index: int) -> float:
    total = sum(scene.duration for scene in scenes)
    elapsed = sum(scene.duration for scene in scenes[: index + 1])
    return elapsed / total if total else 0.0


def build_video(scenes: list[Scene], output: Path, preview_times: Optional[list[float]] = None):
    output.parent.mkdir(parents=True, exist_ok=True)
    phase_map = _phase_lookup()
    if preview_times is not None:
        total = sum(scene.duration for scene in scenes)
        targets = sorted(preview_times)
        current = 0.0
        index = 0
        for scene in scenes:
            end = current + scene.duration
            while index < len(targets) and targets[index] < end:
                local = targets[index] - current
                if scene.kind in ("video_panel", "video_full"):
                    reader = SegmentReader(
                        Path(scene.payload["src"]),
                        scene.payload["start_s"],
                        end_s=scene.payload.get("end_s"),
                    )
                    source = reader.frame_at(scene.payload["start_s"] + local)
                    reader.close()
                    phase = _active_phase(
                        phase_map, scene.payload["start_s"] + local
                    )
                    if scene.kind == "video_panel":
                        active = min(
                            len(scene.payload["items"]) - 1,
                            int(local / scene.duration * len(scene.payload["items"])),
                        )
                        image = _video_panel_frame(source, scene, phase, active)
                    else:
                        image = _compose_video_frame(
                            source, phase, scene.payload["label"]
                        )
                else:
                    image = _render_static(scene, local)
                _header(
                    image,
                    scene.chapter,
                    scene.case_tag,
                    scene.episode_tag,
                    scene.evidence_tag,
                )
                _footer(image, scene.cue(local), scene.chapter, _chapter_progress(scenes, index))
                path = output.with_name(f"preview_{targets[index]:.1f}s.png")
                image.save(path)
                print(f"preview {targets[index]:.1f}s -> {path}")
                index += 1
            current = end
        return

    container = av.open(str(output), mode="w")
    stream = container.add_stream("libx264", rate=FPS)
    stream.width = W
    stream.height = H
    stream.pix_fmt = "yuv420p"
    stream.options = {"crf": "21", "preset": "veryfast"}
    frame_index = 0
    total = sum(scene.duration for scene in scenes)
    for scene_index, scene in enumerate(scenes):
        count = int(round(scene.duration * FPS))
        reader = None
        if scene.kind in ("video_panel", "video_full"):
            reader = SegmentReader(
                Path(scene.payload["src"]),
                scene.payload["start_s"],
                end_s=scene.payload.get("end_s"),
            )
        for local_index in range(count):
            local = local_index / FPS
            if reader is not None:
                source_time = scene.payload["start_s"] + local
                source = reader.frame_at(source_time)
                phase = _active_phase(phase_map, source_time)
                if scene.kind == "video_panel":
                    items = scene.payload["items"]
                    active = min(
                        len(items) - 1,
                        int(local / scene.duration * len(items)),
                    )
                    image = _video_panel_frame(source, scene, phase, active)
                else:
                    image = _compose_video_frame(
                        source, phase, scene.payload["label"]
                    )
            else:
                image = _render_static(scene, local)
            _header(
                image,
                scene.chapter,
                scene.case_tag,
                scene.episode_tag,
                scene.evidence_tag,
            )
            _footer(
                image,
                scene.cue(local),
                scene.chapter,
                _chapter_progress(scenes, scene_index),
            )
            frame = av.VideoFrame.from_ndarray(np.asarray(image), format="rgb24")
            frame.pts = frame_index
            for packet in stream.encode(frame):
                container.mux(packet)
            frame_index += 1
            if frame_index % 500 == 0:
                print(f"encoded {frame_index} frames / ~{int(total * FPS)}", flush=True)
        if reader is not None:
            reader.close()
        print(
            f"scene {scene_index + 1}/{len(scenes)} done at {frame_index / FPS:.1f}s",
            flush=True,
        )
    for packet in stream.encode():
        container.mux(packet)
    container.close()
    print(f"wrote {output} ({frame_index} frames)")


def _render_static(scene: Scene, t: float) -> Image.Image:
    if scene.kind in ("open", "card"):
        return _card(scene, t)
    if scene.kind == "architecture":
        return _architecture_scene(scene, t)
    if scene.kind == "image":
        return _image_scene(scene, t)
    if scene.kind == "duo":
        return _duo_scene(scene, t)
    if scene.kind == "gauge":
        return _gauge_scene(scene, t)
    if scene.kind == "search":
        return _search_scene(scene, t)
    if scene.kind == "stats":
        return _stats_scene(scene, t)
    if scene.kind == "summary":
        return _summary_scene(scene, t)
    raise ValueError(f"unknown scene kind {scene.kind}")


def _write_metadata(scenes: list[Scene], facts: dict, video: Path) -> None:
    out = OUT_ROOT
    cases_dir = out / "cases"
    metadata_dir = out / "metadata"
    cases_dir.mkdir(parents=True, exist_ok=True)
    metadata_dir.mkdir(parents=True, exist_ok=True)

    timeline = []
    subtitles = []
    cursor = 0.0
    for index, scene in enumerate(scenes):
        start = cursor
        end = cursor + scene.duration
        cues = [
            (start + scene.duration * a, start + scene.duration * b, text)
            for a, b, text in scene.cues
        ]
        timeline.append(
            {
                "scene": index,
                "chapter": scene.chapter,
                "chapter_title": CHAPTERS[scene.chapter],
                "kind": scene.kind,
                "title": scene.title,
                "start_s": round(start, 3),
                "end_s": round(end, 3),
                "duration_s": round(scene.duration, 3),
                "case_tag": scene.case_tag,
                "episode_tag": scene.episode_tag,
                "payload": {
                    k: v
                    for k, v in scene.payload.items()
                    if k
                    in (
                        "src",
                        "start_s",
                        "image",
                        "images",
                        "label",
                        "panel_title",
                    )
                },
            }
        )
        for cue_start, cue_end, text in cues:
            subtitles.append(
                {
                    "start_s": round(cue_start, 3),
                    "end_s": round(cue_end, 3),
                    "chapter": scene.chapter,
                    "case": scene.case_tag,
                    "text": text,
                }
            )
        cursor = end
    _write_json(
        metadata_dir / "video_timeline.json",
        {
            "schema": "vln.cap12demo02.video_timeline.v1",
            "fps": FPS,
            "width": W,
            "height": H,
            "total_duration_s": round(cursor, 3),
            "video": str(video),
            "scenes": timeline,
        },
    )
    _write_json(
        metadata_dir / "subtitle_timeline.json",
        {
            "schema": "vln.cap12demo02.subtitle_timeline.v1",
            "language": "zh-CN",
            "font": FONT_REGULAR,
            "cues": subtitles,
        },
    )

    def source(path: Path) -> dict:
        return {
            "path": str(path.relative_to(REPO_ROOT)),
            "sha256": _sha256(path),
            "size_bytes": path.stat().st_size,
        }

    source_index = {
        "schema": "vln.cap12demo02.source_episode_index.v1",
        "generated_utc": _utc_now(),
        "git": {
            "head": __import__("subprocess")
            .run(
                ["git", "rev-parse", "HEAD"],
                cwd=REPO_ROOT,
                capture_output=True,
                text=True,
            )
            .stdout.strip()
        },
        "video": source(video),
        "episodes": {
            "case_a_binding_recovery": {
                "episode": facts["demo"]["session_id"],
                "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实视频 + 真实模型调用",
                "evidence_root": str(DEMO01.relative_to(REPO_ROOT)),
                "key_files": [
                    source(DEMO01 / "metadata" / "run_summary.json"),
                    source(DEMO01 / "logs" / "phase_events.json"),
                    source(
                        DEMO01
                        / "raw"
                        / "run"
                        / "target_binding"
                        / "recovery_assessment.json"
                    ),
                ],
            },
            "case_b_occlusion_recovery": {
                "episode": "cap-12-01-04b-real-01 / S4_w7_short_aisle / run_01",
                "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实相机图像 + 真实模型调用",
                "evidence_root": str(CASE_B.relative_to(REPO_ROOT)),
                "key_files": [
                    source(CASE_B / "target_verification" / "result.json"),
                ],
            },
            "case_c_steering_recovery": {
                "episode": "cap-12-02-01 / S4_w7_recovery_r4",
                "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实运动学检查与状态日志",
                "evidence_root": str(CASE_C.relative_to(REPO_ROOT)),
                "key_files": [
                    source(CASE_C / "alignment" / "result.json"),
                    source(CASE_C / "entry" / "result.json"),
                    source(CASE_C / "refinement" / "result.json"),
                ],
            },
            "case_d_safe_stop": {
                "episode": "cap-12-03-03-03-run-01 / mh_w7_090_run_01",
                "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实相机图像与安全停止日志",
                "evidence_root": str(CASE_D.relative_to(REPO_ROOT)),
                "key_files": [source(CASE_D / "result.json")],
            },
            "case_e_full_loop": {
                "episode": facts["demo"]["session_id"],
                "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实视频 + 最终验证",
                "evidence_root": str(DEMO01.relative_to(REPO_ROOT)),
                "key_files": [
                    source(DEMO_VIDEO),
                    source(DEMO01 / "logs" / "final_verification.json"),
                ],
            },
        },
    }
    _write_json(metadata_dir / "source_episode_index.json", source_index)

    _write_json(
        cases_dir / "case_a_binding_recovery.json",
        {
            "case": "A",
            "title": "目标绑定恢复",
            "episode": facts["demo"]["session_id"],
            "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实视频 + 真实模型调用",
            "events": facts["demo"]["binding_items"],
            "final_target": facts["demo"]["target_bay"],
            "model_transient_binding": facts["demo"]["bound_bay"],
            "accepted_independent_vacant_views": facts["demo"]["accepted_count"],
            "not_claimed": "没有把模型单次预测当作最终结果，也没有改动历史证据（evidence）。",
        },
    )
    _write_json(
        cases_dir / "case_b_occlusion_recovery.json",
        {
            "case": "B",
            "title": "遮挡下的多视角恢复",
            "episode": "cap-12-01-04b-real-01 / S4_w7_short_aisle / run_01",
            "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实相机图像 + 真实模型调用",
            "attempt_1_skip_reason": facts["case_b"]["attempt1_skip"],
            "attempt_1_skip_reason_cn": "目标区域被遮挡（target_region_occluded）",
            "candidate_views": facts["case_b"]["candidate_count"],
            "occluders": facts["case_b"]["occluder_count"],
            "selected_views": facts["case_b"]["selected_count"],
            "valid_vacant_evidence": 2,
            "not_claimed": "被遮挡画面没有被当作空闲证据；示意图不代表真实相机位置。",
        },
    )
    _write_json(
        cases_dir / "case_c_steering_recovery.json",
        {
            "case": "C",
            "title": "转向超限与路径恢复",
            "episode": "cap-12-02-01 / S4_w7_recovery_r4",
            "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实运动学检查与状态日志",
            "initial_required_steer_deg": facts["case_c"]["initial_steer"],
            "max_steer_deg": facts["case_c"]["limit_steer"],
            "adjusted_required_steer_deg": facts["case_c"]["final_steer"],
            "entry_decision": facts["case_c"]["entry_decision"],
            "entry_decision_cn": "进入完成（ENTRY_COMPLETED）",
            "refinement_status": facts["case_c"]["refine_status"],
            "refinement_status_cn": "部分通过（PARTIAL）",
            "refinement_decision": facts["case_c"]["refine_decision"],
            "refinement_decision_cn": "姿态微调未通过（REFINEMENT_FAILED）",
            "not_claimed": "该真实运行记录（Episode）只展示进入车位（Entry）恢复成功，不标注完整泊车通过（PASS）。",
        },
    )
    _write_json(
        cases_dir / "case_d_safe_stop.json",
        {
            "case": "D",
            "title": "证据不足时安全停止",
            "episode": "cap-12-03-03-03-run-01 / mh_w7_090_run_01",
            "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实相机图像与安全停止日志",
            "verification_stage": facts["case_d"]["verification_stage"],
            "verification_stage_cn": "未验证（UNVERIFIED）",
            "candidate_views": facts["case_d"]["candidate_count"],
            "valid_views": 0,
            "reasons": facts["case_d"]["reasons"],
            "reasons_cn": ["无有效恢复视角（no_valid_recovery_view）", "有效观察少于两个（fewer_than_two_observations）"],
            "entry_executed": False,
            "not_claimed": "安全停止（SAFE_STOP）不是完整任务成功，也没有被包装成泊车完成。",
        },
    )
    _write_json(
        cases_dir / "case_e_full_loop.json",
        {
            "case": "E",
            "title": "完整泊车闭环",
            "episode": facts["demo"]["session_id"],
            "evidence_level": "真实 CARLA 运行记录（Episode）+ 真实视频 + 最终验证",
            "metrics": {
                "verifier": f"{facts['demo']['verifier_passed']}/{facts['demo']['verifier_total']}",
                "gate": f"{facts['demo']['gate_passed']}/{facts['demo']['gate_total']}",
                "center_error_m": facts["demo"]["center_error"],
                "heading_error_deg": facts["demo"]["heading_error"],
                "boundary_clearance_m": facts["demo"]["boundary"],
                "obstacle_clearance_m": facts["demo"]["obstacle"],
                "collisions": 0,
                "kernel_motions": facts["demo"]["motions"],
            },
            "not_claimed": "指标只属于 DEMO-01 本次运行；不与其他真实运行记录（Episode）混用。",
        },
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--preview", nargs="*", type=float, default=None)
    parser.add_argument(
        "--output",
        default=str(
            OUT_ROOT / "video" / "vln_avp_intelligence_recovery_demo_cn.mp4"
        ),
    )
    args = parser.parse_args()
    facts = _load_facts()
    scenes = _load_scenes(facts)
    source_note = {
        "案例一 · 目标绑定恢复": "来源：cap12-demo-01-run-01",
        "案例二 · 遮挡恢复": "来源：cap-12-01-04b-real-01 / S4_w7_short_aisle / run_01",
        "案例三 · 转向恢复": "来源：cap-12-02-01 / S4_w7_recovery_r4",
        "案例四 · 安全停止": "来源：cap-12-03-03-03-run-01 / mh_w7_090_run_01",
        "案例五 · 完整闭环": "来源：cap12-demo-01-run-01",
    }
    for scene in scenes:
        if scene.case_tag in source_note and scene.kind not in ("card", "open"):
            scene.payload.setdefault("episode_note", source_note[scene.case_tag])
    total = sum(scene.duration for scene in scenes)
    print(f"scenes={len(scenes)} total={total:.1f}s frames~{int(total * FPS)}")
    if args.preview is not None:
        build_video(scenes, Path(args.output), preview_times=args.preview or [5, 40])
        return 0
    output = Path(args.output)
    build_video(scenes, output)
    _write_metadata(scenes, facts, output)
    print(f"sha256={_sha256(output)} size={output.stat().st_size}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
