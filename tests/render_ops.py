# 把 stick_debug.js 录制的画布图元重放成 PNG(只画线/圆/矩形,文字跳过)
import json, re, sys
from PIL import Image, ImageDraw

def parse_color(c):
    if not isinstance(c, str):
        return (200, 200, 200, 255)
    m = re.match(r"rgba?\(([^)]+)\)", c)
    if m:
        parts = [float(p) for p in m.group(1).split(",")]
        if len(parts) == 3:
            parts.append(1.0)
        return (int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3] * 255))
    named = {"#0b1117": (11, 17, 23, 255)}
    if c.startswith("#"):
        v = c[1:]
        if len(v) == 6:
            return (int(v[0:2], 16), int(v[2:4], 16), int(v[4:6], 16), 255)
        if len(v) == 8:
            return (int(v[0:2], 16), int(v[2:4], 16), int(v[4:6], 16), int(v[6:8], 16))
    return (200, 200, 200, 255)

frame = int(sys.argv[1]) if len(sys.argv) > 1 else 2
frames = json.load(open(__file__.rsplit("/", 1)[0] + "/out_stick_frames.json"))
ops = frames[frame]

W, H = 960, 600
BG = (11, 17, 23)
im = Image.new("RGB", (W, H), BG)
dr = ImageDraw.Draw(im)

def blend(color):
    r, g, b, a = color
    k = a / 255
    return (int(r * k + BG[0] * (1 - k)), int(g * k + BG[1] * (1 - k)), int(b * k + BG[2] * (1 - k)))

for op in ops:
    color = blend(parse_color(op.get("style")))
    if op["t"] == "path" and op.get("d"):
        pts = []
        for seg in op["d"]:
            if seg[0] == "M" or seg[0] == "L":
                pts.append((seg[1], seg[2]))
            elif seg[0] == "A":
                _, x, y, r = seg
                dr.ellipse([x - r, y - r, x + r, y + r], outline=color, width=max(1, int(op.get("w", 1))))
        if len(pts) > 1:
            dr.line(pts, fill=color, width=max(1, int(op.get("w", 1))))
    elif op["t"] == "fillpath" and op.get("d"):
        pts = [(s[1], s[2]) for s in op["d"] if s[0] in ("M", "L")]
        arcs = [s for s in op["d"] if s[0] == "A"]
        for _, x, y, r in arcs:
            dr.ellipse([x - r, y - r, x + r, y + r], fill=color)
        if len(pts) > 2:
            dr.polygon(pts, fill=color)
    elif op["t"] == "rect":
        box = [op["x"], op["y"], op["x"] + op["w"], op["y"] + op["h"]]
        if op.get("fill"):
            dr.rectangle(box, fill=color)
        else:
            dr.rectangle(box, outline=color)

out = __file__.rsplit("/", 1)[0] + f"/out_stick_{frame}.png"
im.save(out)
print(out)
