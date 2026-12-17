"""The SO101 Studio icon: a leader arm (amber, left) and a follower arm (bone, right) facing each other.

One drawing at three levels of detail: "full" (64 px and up), "small" (32 px), "tiny" (16 px).
Plain hex colours with opacity attributes, so every SVG renderer (cairo, iconutil, browsers) agrees.
"""
AMBER, BONE, TILE, EDGE = "#e0703a", "#ede6d6", "#1a1a18", "#fffff5"
DY = -40                                   # lifts the pair to the tile's optical centre


def _arm(color, flip):
    f = (lambda x: 1024 - x) if flip else (lambda x: x)
    y = lambda v: v + DY
    sh, el, wr = (270, 720), (330, 420), (430, 350)
    pts = " ".join(f"{f(x)},{y(v)}" for x, v in (sh, el, wr))
    base_x = min(f(170), f(370))
    out = [
        f'<rect x="{base_x}" y="{y(742)}" width="200" height="76" rx="22" fill="{color}"></rect>',
        f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="72" stroke-linecap="round" stroke-linejoin="round"></polyline>',
        # gripper: a palm wider than the forearm, two short jaws reaching toward the other arm
        f'<line x1="{f(396)}" y1="{y(301)}" x2="{f(464)}" y2="{y(399)}" stroke="{color}" stroke-width="32" stroke-linecap="round"></line>',
        f'<line x1="{f(396)}" y1="{y(301)}" x2="{f(424)}" y2="{y(281)}" stroke="{color}" stroke-width="28" stroke-linecap="round"></line>',
        f'<line x1="{f(464)}" y1="{y(399)}" x2="{f(492)}" y2="{y(379)}" stroke="{color}" stroke-width="28" stroke-linecap="round"></line>',
    ]
    for (x, v), r in ((sh, 44), (el, 40)):
        out.append(f'<circle cx="{f(x)}" cy="{y(v)}" r="{r}" fill="{TILE}" stroke="{color}" stroke-width="20"></circle>')
    return out


def _bold_arm(color, flip, width):
    f = (lambda x: 1024 - x) if flip else (lambda x: x)
    pts = " ".join(f"{f(x)},{v + DY}" for x, v in ((250, 820), (320, 440), (410, 380)))
    return [f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linecap="round" stroke-linejoin="round"></polyline>']


def svg(size, label=None, level="full"):
    attrs = f'role="img" aria-label="{label}"' if label else 'aria-hidden="true"'
    body = [f'<rect width="1024" height="1024" rx="228" fill="{TILE}"></rect>']
    if level == "full":
        body.append(f'<rect x="6" y="6" width="1012" height="1012" rx="222" fill="none" stroke="{EDGE}" stroke-opacity="0.1" stroke-width="4"></rect>')
        body.append(f'<line x1="512" y1="{250 + DY}" x2="512" y2="{830 + DY}" stroke="{EDGE}" stroke-opacity="0.16" stroke-width="8" stroke-dasharray="4 26" stroke-linecap="round"></line>')
        body += _arm(AMBER, False) + _arm(BONE, True)
    else:
        width = 130 if level == "small" else 170
        body += _bold_arm(AMBER, False, width) + _bold_arm(BONE, True, width)
    return f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" viewBox="0 0 1024 1024" {attrs}>' + "".join(body) + "</svg>"
