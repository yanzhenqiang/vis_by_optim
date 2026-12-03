# 把 action_debug.js 的输出重放成一张动作总览图: 每个动作一行两帧
import json, re
from PIL import Image, ImageDraw

def parse_color(c):
    m = re.match(r"rgba?\(([^)]+)\)", c or "")
    if m:
        p = [float(x) for x in m.group(1).split(",")]
        if len(p) == 3: p.append(1.0)
        return (int(p[0]), int(p[1]), int(p[2]), int(p[3] * 255))
    if isinstance(c, str) and c.startswith("#") and len(c) == 7:
        return (int(c[1:3], 16), int(c[3:5], 16), int(c[5:7], 16), 255)
    return (200, 200, 200, 255)

BG = (11, 17, 23)
def blend(c):
    r, g, b, a = c
    k = a / 255
    return (int(r*k + BG[0]*(1-k)), int(g*k + BG[1]*(1-k)), int(b*k + BG[2]*(1-k)))

data = json.load(open(__file__.rsplit("/", 1)[0] + "/out_actions.json"))
actions = list(data.keys())
CW, CH = 480, 300   # 每帧裁中间区域 (root 480 附近, y 300..600)
COLS = 2
W, H = CW * COLS + 240, CH * len(actions)
im = Image.new("RGB", (W, H), BG)
dr = ImageDraw.Draw(im)

for row, key in enumerate(actions):
    dr.text((10, row * CH + CH // 2), key, fill=(99, 230, 212))
    for col, ops in enumerate(data[key]):
        ox = 200 + col * CW
        oy = row * CH - 320     # 把 y 300..600 映射到 0..CH
        for op in ops:
            color = blend(parse_color(op.get("style")))
            if op["t"] == "path" and op.get("d"):
                pts = []
                for seg in op["d"]:
                    if seg[0] in ("M", "L"):
                        pts.append((seg[1] + ox - 240, seg[2] + oy))
                    elif seg[0] == "A":
                        _, x, y, r = seg
                        dr.ellipse([x + ox - 240 - r, y + oy - r, x + ox - 240 + r, y + oy + r],
                                   outline=color, width=2)
                if len(pts) > 1:
                    dr.line(pts, fill=color, width=2)

out = __file__.rsplit("/", 1)[0] + "/out_actions.png"
im.save(out)
print(out)
