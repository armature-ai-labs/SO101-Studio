"""
Regenerates the app icon files from icon_art.py (the one drawing). Run after changing the art:
    pip install cairosvg pillow && python desktop/icons/make_icons.py
Writes: icon.svg (master), icon-<size>.png, icon.icns (macOS), icon.ico (Windows), static/desktop/icon.svg.
16 and 32 px use the art's simplified levels, so they are drawn, not shrunk.
"""

import io
import os
import sys

import cairosvg
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from icon_art import svg  # noqa: E402

LEVEL = {16: "tiny", 32: "small"}
SIZES = (16, 32, 48, 64, 128, 256, 512, 1024)


def render(size):
    data = cairosvg.svg2png(bytestring=svg(size, None, LEVEL.get(size, "full")).encode(),
                            output_width=size, output_height=size)
    return Image.open(io.BytesIO(data)).convert("RGBA")


def main():
    master = svg(1024, "SO101 Studio")
    with open(os.path.join(HERE, "icon.svg"), "w") as f:
        f.write(master)
    static = os.path.join(HERE, "..", "..", "static", "desktop", "icon.svg")
    with open(static, "w") as f:
        f.write(master)
    images = {size: render(size) for size in SIZES}
    for size, im in images.items():
        im.save(os.path.join(HERE, f"icon-{size}.png"))
    big = images[1024]
    big.save(os.path.join(HERE, "icon.icns"), append_images=[images[s] for s in (16, 32, 64, 128, 256, 512)])
    images[256].save(os.path.join(HERE, "icon.ico"), sizes=[(s, s) for s in (16, 32, 48, 64, 128, 256)],
                     append_images=[images[s] for s in (16, 32, 48, 64, 128)])
    print("wrote", ", ".join(sorted(os.listdir(HERE))))


if __name__ == "__main__":
    main()
