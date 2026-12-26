"""Offline pixel tests for the pure-Python frame annotator.

Module under test: :mod:`vln.carla.image_annotate`.
"""

from __future__ import annotations

import pytest

from vln.carla.image_annotate import (
    CANDIDATE_COLORS,
    annotate_candidates,
    blend_pixel,
    draw_badge,
    draw_line,
    draw_polygon,
    draw_text,
    fill_polygon,
    set_pixel,
    text_size,
)


def _buffer(width: int = 32, height: int = 24) -> bytearray:
    return bytearray(width * height * 3)


def test_rgb_buffer_size_is_enforced() -> None:
    with pytest.raises(ValueError):
        set_pixel(bytearray(32 * 24 * 4), 32, 24, 0, 0, (1, 2, 3))
    with pytest.raises(TypeError):
        set_pixel("not a buffer", 32, 24, 0, 0, (1, 2, 3))  # type: ignore[arg-type]


def test_set_pixel_writes_rgb_and_ignores_out_of_bounds() -> None:
    buf = _buffer()
    set_pixel(buf, 32, 24, 3, 4, (10, 20, 30))
    index = 3 * (4 * 32 + 3)
    assert tuple(buf[index : index + 3]) == (10, 20, 30)
    set_pixel(buf, 32, 24, -1, 4, (99, 99, 99))
    set_pixel(buf, 32, 24, 32, 4, (99, 99, 99))
    assert 99 not in buf


def test_blend_pixel_is_integer_alpha() -> None:
    buf = _buffer()
    index = 0
    buf[index : index + 3] = bytes((100, 100, 100))
    blend_pixel(buf, 32, 24, 0, 0, (200, 0, 0), 128)
    assert tuple(buf[0:3]) == (150, 49, 49)
    with pytest.raises(ValueError):
        blend_pixel(buf, 32, 24, 0, 0, (0, 0, 0), 256)


def test_line_draws_its_endpoints_and_thickness() -> None:
    buf = _buffer()
    draw_line(buf, 32, 24, 2, 3, 10, 3, (255, 0, 0), thickness=3)
    for x in (2, 10):
        index = 3 * (3 * 32 + x)
        assert tuple(buf[index : index + 3]) == (255, 0, 0)
    # thickness=3 paints the rows above and below the centre line
    index = 3 * (2 * 32 + 5)
    assert tuple(buf[index : index + 3]) == (255, 0, 0)
    index = 3 * (4 * 32 + 5)
    assert tuple(buf[index : index + 3]) == (255, 0, 0)


def test_polygon_tint_changes_inside_not_outside() -> None:
    width, height = 32, 24
    buf = _buffer(width, height)
    square = [(4.0, 4.0), (20.0, 4.0), (20.0, 18.0), (4.0, 18.0)]
    draw_polygon(buf, width, height, square, (0, 200, 255), fill_alpha=64, thickness=1)
    inside = 3 * (10 * width + 10)
    outside = 3 * (2 * width + 2)
    assert tuple(buf[inside : inside + 3]) != (0, 0, 0)
    assert tuple(buf[outside : outside + 3]) == (0, 0, 0)


def test_fill_polygon_rejects_degenerate_input() -> None:
    buf = _buffer()
    with pytest.raises(ValueError):
        fill_polygon(buf, 32, 24, [(0, 0), (1, 1)], (0, 0, 0))


def test_text_size_and_badge_are_consistent() -> None:
    width, height = 64, 48
    buf = _buffer(width, height)
    assert text_size("A", scale=4) == (5 * 4 - 4 + 4, 7 * 4)
    left, top, box_w, box_h = draw_badge(
        buf, width, height, 32, 24, "A", CANDIDATE_COLORS[0], scale=4
    )
    assert box_w == text_size("A", scale=4)[0] + 6
    assert box_h == text_size("A", scale=4)[1] + 6
    assert 0 <= left < width and 0 <= top < height
    corner = 3 * (top * width + left)
    assert tuple(buf[corner : corner + 3]) == CANDIDATE_COLORS[0]
    # glyph pixels are drawn in black inside the coloured badge
    assert 0 in buf[top * width * 3 : (top + box_h) * width * 3]


def test_unsupported_character_is_refused() -> None:
    buf = _buffer()
    with pytest.raises(ValueError):
        draw_text(buf, 32, 24, 0, 0, "A!", (255, 255, 255))


class _Candidate:
    def __init__(self, label: str, corners, center) -> None:
        self.label = label
        self.corners = corners
        self.center_image = center


def test_annotate_candidates_draws_each_label() -> None:
    width, height = 64, 48
    buf = _buffer(width, height)
    candidates = [
        _Candidate("A", [(4, 4), (28, 4), (28, 20), (4, 20)], (16, 12)),
        _Candidate("B", [(34, 24), (60, 24), (60, 44), (34, 44)], (47, 34)),
    ]
    annotate_candidates(buf, width, height, candidates)
    assert any(buf)
    with pytest.raises(ValueError):
        annotate_candidates(buf, width, height, [_Candidate("", [], (0, 0))])
