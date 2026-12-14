#!/usr/bin/env python
"""Build one MP4 from the existing real full-parking scenario videos.

Segments:
  1. CAP-08C-02   W6 (yaw -75) -> bay03, full parking PASS
  2. CAP-12-DEMO-01 W7 (yaw -90) -> bay03, full parking PASS (30/30)
  3. CARLA-DEMO-02 run6 W4 -> bay03, full parking PASS (legacy 9-check verdict)

The AB-02 run-w7-01 Episode is full parking PASS but has no continuous video;
the comparable W7 recording from CAP-12-DEMO-01 is used and labelled.

No new CARLA run and no source evidence is modified.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[1]
FFMPEG = Path("/home/gaosong/anaconda3/envs/venv/bin/ffmpeg")
FFPROBE = Path("/home/gaosong/anaconda3/envs/venv/bin/ffprobe")
FONT = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
W, H = 854, 480
FPS = 20


def _font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(str(FONT), size, index=2)


def _card(path: Path, title: str, lines: list[str], accent: str = "#ffcc00") -> None:
    image = Image.new("RGB", (W, H), "#101216")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, W, 8), fill=accent)
    draw.rectangle((0, H - 8, W, H), fill=accent)
    draw.text((W / 2, 150), title, font=_font(40), fill="#ffffff", anchor="mm")
    y = 230
    for line in lines:
        draw.text((W / 2, y), line, font=_font(24), fill="#d8dde6", anchor="mm")
        y += 44
    image.save(path)


def _probe(path: Path) -> dict:
    result = subprocess.run(
        [
            str(FFPROBE),
            "-v",
            "error",
            "-show_entries",
            "format=duration,size",
            "-show_entries",
            "stream=codec_name,width,height,r_frame_rate",
            "-of",
            "json",
            str(path),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return json.loads(result.stdout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/vln-avp-parking-compilation/run-01",
    )
    args = parser.parse_args(argv)
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    sources = {
        "w6_cap08c02": (
            REPO_ROOT / "docs/evidence/vln-avp-cap-08c-02-demo/parking_demo.mp4"
        ),
        "w7_cap12demo01": (
            REPO_ROOT
            / "docs/evidence/cap-12-demo-01/run-01/video/vln_avp_parking_demo.mp4"
        ),
        "w4_carlademo02": (
            REPO_ROOT / "docs/evidence/carla-demo-02/vln_avp_parking_demo_02.mp4"
        ),
    }
    for path in sources.values():
        if not path.is_file():
            raise SystemExit(f"missing source video: {path}")

    _card(
        output / "title_00.png",
        "VLN-AVP 完整泊车场景合集",
        [
            "3 个真实 CARLA Episode · 单 Session · Agent-Kernel 授权",
            "W6 / W7 / W4 起点 → bay03 完整泊车",
            "不同 Episode 顺序拼接，非同一次连续运行",
        ],
    )
    _card(
        output / "title_01.png",
        "场景 1   W6 (yaw -75) → bay03",
        [
            "CAP-08C-02 · 完整泊车 PASS",
            "最终 0.0594 m / 2.16° · 边界 0.16 m · 0 碰撞",
            "来源：vln-avp-cap-08c-02-demo/parking_demo.mp4",
        ],
    )
    _card(
        output / "title_02.png",
        "场景 2   W7 (yaw -90) → bay03",
        [
            "CAP-12-DEMO-01 · 完整泊车 PASS",
            "最终 0.0593 m / 2.15° · FinalParkingVerifier 30/30",
            "0 碰撞 · 目标绑定恢复后自主纠正",
        ],
    )
    _card(
        output / "title_03.png",
        "场景 3   W4 → bay03",
        [
            "CARLA-DEMO-02 run6 · 完整泊车 PASS",
            "最终 0.079 m / 3.55° · 边界 0.08 m",
            "源视频为 320×180 / 5 fps，已上采样到 854×480 / 20 fps",
        ],
    )
    _card(
        output / "title_04.png",
        "AB-02 完整泊车 Episode",
        [
            "docs/evidence/ab-02/carla/run-w7-01 · PASS",
            "7 次 Kernel 运动 · FinalParkingVerifier 30/30 · 0 碰撞",
            "最终 0.0593 m / 2.1512°；该 Episode 未录制连续视频",
            "本合集使用同场景 CAP-12-DEMO-01 视频",
        ],
    )

    output_video = output / "vln_avp_parking_scenarios.mp4"
    command = [
        str(FFMPEG),
        "-y",
        "-loglevel",
        "error",
        "-loop",
        "1",
        "-t",
        "4",
        "-i",
        str(output / "title_00.png"),
        "-i",
        str(sources["w6_cap08c02"]),
        "-loop",
        "1",
        "-t",
        "4",
        "-i",
        str(output / "title_01.png"),
        "-i",
        str(sources["w7_cap12demo01"]),
        "-loop",
        "1",
        "-t",
        "4",
        "-i",
        str(output / "title_02.png"),
        "-i",
        str(sources["w4_carlademo02"]),
        "-loop",
        "1",
        "-t",
        "4",
        "-i",
        str(output / "title_03.png"),
        "-loop",
        "1",
        "-t",
        "5",
        "-i",
        str(output / "title_04.png"),
        "-filter_complex",
        (
            "[0:v]scale=854:480,setsar=1,fps=20,format=yuv420p[t0];"
            "[1:v]scale=854:480:flags=lanczos,setsar=1,fps=20,format=yuv420p[v1];"
            "[2:v]scale=854:480,setsar=1,fps=20,format=yuv420p[t1];"
            "[3:v]scale=854:480:flags=lanczos,setsar=1,fps=20,format=yuv420p[v2];"
            "[4:v]scale=854:480,setsar=1,fps=20,format=yuv420p[t2];"
            "[5:v]scale=854:480:flags=lanczos,setsar=1,fps=20,format=yuv420p[v3];"
            "[6:v]scale=854:480,setsar=1,fps=20,format=yuv420p[t3];"
            "[7:v]scale=854:480,setsar=1,fps=20,format=yuv420p[t4];"
            "[t0][v1][t1][v2][t2][v3][t3][t4]concat=n=8:v=1:a=0[out]"
        ),
        "-map",
        "[out]",
        "-c:v",
        "mpeg4",
        "-q:v",
        "3",
        "-movflags",
        "+faststart",
        str(output_video),
    ]
    subprocess.run(command, check=True)

    metadata = {
        "schema": "vln.skill.parking_compilation.v1",
        "output": str(output_video.relative_to(REPO_ROOT)),
        "resolution": [W, H],
        "fps": FPS,
        "codec": "mpeg4",
        "segments": [
            {
                "title": "W6 yaw -75 -> bay03",
                "source_episode": "CAP-08C-02 demo",
                "source": str(sources["w6_cap08c02"].relative_to(REPO_ROOT)),
                "result": "PASS",
                "final_metrics": {
                    "distance_to_center_m": 0.0594,
                    "heading_error_deg": 2.1568,
                    "boundary_clearance_m": 0.16,
                },
                "source_probe": _probe(sources["w6_cap08c02"]),
            },
            {
                "title": "W7 yaw -90 -> bay03",
                "source_episode": "CAP-12-DEMO-01",
                "source": str(sources["w7_cap12demo01"].relative_to(REPO_ROOT)),
                "result": "PASS",
                "final_metrics": {
                    "distance_to_center_m": 0.0593,
                    "heading_error_deg": 2.1511,
                    "boundary_clearance_m": 0.16,
                    "final_verifier_checks": "30/30",
                },
                "source_probe": _probe(sources["w7_cap12demo01"]),
            },
            {
                "title": "W4 -> bay03",
                "source_episode": "CARLA-DEMO-02 run6",
                "source": str(sources["w4_carlademo02"].relative_to(REPO_ROOT)),
                "result": "PASS (legacy 9-check parking verdict)",
                "final_metrics": {
                    "distance_to_center_m": 0.079,
                    "heading_error_deg": 3.55,
                    "boundary_clearance_m": 0.08,
                },
                "note": "source is 320x180 / 5 fps; upscaled",
                "source_probe": _probe(sources["w4_carlademo02"]),
            },
        ],
        "ab02_run_w7_01": {
            "episode": "docs/evidence/ab-02/carla/run-w7-01",
            "video": None,
            "note": (
                "AB-02 full-parking Episode PASS but no continuous video was "
                "recorded; CAP-12-DEMO-01 is the same W7 yaw -90 scene"
            ),
        },
        "output_probe": _probe(output_video),
    }
    (output / "metadata.json").write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(
        {
            "output": str(output_video),
            "probe": metadata["output_probe"],
            "segments": [
                {
                    "title": item["title"],
                    "source": item["source_episode"],
                    "result": item["result"],
                }
                for item in metadata["segments"]
            ],
        },
        indent=2,
        ensure_ascii=False,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())