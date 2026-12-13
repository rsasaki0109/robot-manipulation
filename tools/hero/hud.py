"""Label the RNE frames rendered by `hero` and encode docs/hero.gif.

    python3 tools/hero/hud.py FRAMES_DIR TRACE OUT_GIF

Needs pillow and ffmpeg. Titles, statuses and the timeline are drawn from the
same trace the 3D frames came from.
"""

import json
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H, BAR_H = 960, 540, 72
FG = (230, 237, 243)
MUTED = (139, 148, 158)
GRID = (48, 54, 61)
CLASSICAL = (240, 136, 62)
LEARNED = (63, 185, 80)
HAND = (248, 81, 73)
BG = (13, 17, 23)


def font(size, bold=False):
    names = ["Inter-Bold.otf" if bold else "Inter-Medium.otf", "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"]
    for name in names:
        for root in ["/usr/share/fonts/opentype/inter", "/usr/share/fonts/truetype/dejavu"]:
            p = Path(root) / name
            if p.exists():
                return ImageFont.truetype(str(p), size)
    return ImageFont.load_default()


def main(frames_dir, trace, out_gif):
    frames_dir = Path(frames_dir)
    info = json.loads((frames_dir / "frames.json").read_text())
    meta, times = info["meta"], info["times"]
    with open(trace) as f:
        rows = [json.loads(line) for line in f if line.strip()][1:]
    sim_end = rows[-1]["t"]

    def row(t):
        return rows[min(int(round(t / 0.02)), len(rows) - 1)]

    panels = [
        ("direct", "Classical sweep", "waits for the hand to leave", CLASSICAL, meta["direct_end_s"]),
        ("selected", "Learned via-point · certified", "swings under the hand's forecast", LEARNED, meta["selected_end_s"]),
    ]
    f_title, f_big, f_sub, f_small = font(22, True), font(26, True), font(14), font(13, True)

    with tempfile.TemporaryDirectory() as tmp:
        for k, t in enumerate(times):
            canvas = Image.new("RGB", (W, H + BAR_H), BG)
            for p in range(2):
                canvas.paste(Image.open(frames_dir / f"f{k:03d}-{p}.png").convert("RGB"), (480 * p, 0))
            # darken the top and bottom bands for legibility
            shade = Image.new("L", (W, H), 0)
            sd = ImageDraw.Draw(shade)
            for y in range(90):
                sd.line([(0, y), (W, y)], fill=int(190 * (1 - y / 90) ** 1.5))
            for y in range(70):
                sd.line([(0, H - 1 - y), (W, H - 1 - y)], fill=int(170 * (1 - y / 70) ** 1.5))
            canvas.paste(Image.new("RGB", (W, H), BG), (0, 0), shade)
            d = ImageDraw.Draw(canvas)
            d.line([(480, 0), (480, H)], fill=GRID, width=2)

            for p, (key, title, sub, color, end_s) in enumerate(panels):
                cx = 240 + 480 * p
                d.text((cx, 18), title, font=f_title, fill=color, anchor="mt")
                d.text((cx, 48), sub, font=f_sub, fill=MUTED, anchor="mt")
                if t >= end_s:
                    status, sc = f"arrived  {end_s:.2f} s", color
                elif key == "direct" and t > 0.1 and row(t)[key] == row(t - 0.06)[key]:
                    status, sc = "waiting for the hand…", HAND
                else:
                    status, sc = "moving", FG
                d.text((cx, H - 22), status, font=f_big, fill=sc, anchor="mb")

            # timeline
            x0, x1 = 205, W - 70
            sx = lambda s: x0 + (x1 - x0) * s / sim_end  # noqa: E731
            for r, (_, title, _, color, end_s) in enumerate(panels):
                y = H + 14 + r * 22
                d.text((x0 - 10, y + 6), ["classical", "learned"][r], font=f_small, fill=MUTED, anchor="rm")
                d.rounded_rectangle([x0, y, x1, y + 12], radius=6, fill=GRID)
                if t > 0:
                    d.rounded_rectangle([x0, y, sx(min(t, end_s)), y + 12], radius=6, fill=color)
                d.text((x1 + 8, y + 6), f"{end_s:.2f} s", font=f_small, fill=FG, anchor="lm")
            hx = sx(2.0)
            for y in range(H + 8, H + BAR_H - 16, 6):
                d.line([(hx, y), (hx, y + 3)], fill=HAND, width=2)
            d.text((hx, H + BAR_H - 3), "hand forecast to leave", font=font(11, True), fill=HAND, anchor="mb")
            tx = sx(t)
            d.line([(tx, H + 6), (tx, H + 52)], fill=FG, width=2)
            d.text((16, H + 31), f"t = {t:.2f} s", font=font(15, True), fill=FG, anchor="lm")
            canvas.save(Path(tmp) / f"h{k:03d}.png")

        fps = round(1 / (times[1] - times[0]))
        subprocess.run(
            [
                "ffmpeg", "-loglevel", "error", "-y", "-framerate", str(fps),
                "-i", str(Path(tmp) / "h%03d.png"),
                "-vf", "split[a][b];[a]palettegen=max_colors=192:stats_mode=diff[p];"
                "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                "-loop", "0", out_gif,
            ],
            check=True,
        )
        Image.open(Path(tmp) / f"h{len(times) - 1:03d}.png").save(Path(out_gif).with_suffix(".png"))


if __name__ == "__main__":
    main(*sys.argv[1:4])
