import sys
from pathlib import Path

from PIL import Image, ImageDraw

d = Path(sys.argv[1])
files = sorted(d.glob("*.png"))
files = [f for f in files if f.name != "sheet.png"]
w = 384
cols = 4
rows = (len(files) + cols - 1) // cols
sheet = Image.new("RGB", (w * cols, w * rows), "white")
for i, f in enumerate(files):
    im = Image.open(f).convert("RGB").resize((w, w))
    ImageDraw.Draw(im).text((6, 6), f.stem, fill="black")
    sheet.paste(im, ((i % cols) * w, (i // cols) * w))
sheet.save(d / "sheet.png")
