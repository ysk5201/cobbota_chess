"""撮った画像を1つのGIFにまとめる。"""
import sys
from pathlib import Path

from PIL import Image

build, out = Path(__file__).resolve().parent / "build", sys.argv[1]
frames = [Image.open(f).resize((480, 360)).quantize(64) for f in sorted(build.glob("frame_*.ppm"))]
frames[0].save(out, save_all=True, append_images=frames[1:], duration=120, loop=0, optimize=True)
print(f"{out}: {len(frames)}枚")
