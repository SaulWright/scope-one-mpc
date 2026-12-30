#!/usr/bin/env python3
"""Builds the Scope One skin into plugins/Scope One/skins/ (the build copies it verbatim).

    python3 tools/build.py "plugins/Scope One"            # once, for build/params.json
    python3 "plugins/Scope One/art/make_skins.py"         # gen_ui.py + the changes below -> skins/
    python3 tools/build.py "plugins/Scope One"            # copies skins/

gen_ui.py makes the controls, bindings, overlays and Q-Link map from ui.json; this script then
  - moves the 16 controls into four columns on the right (vertical cells: name, control, value);
  - draws the dark panel, the black scope screen with its graticule, and all control graphics;
  - adds the display: a colour layer (follows "Colour"), over it 21 x 21 opaque black tiles, each a
    film strip of masks with a thin see-through line piece between two of its 24 edge points, so
    the colour shows only along the trace; then the graticule, the correlation bar, the L/R LED
    meters, the phase warning lamp and the correlation readout;
  - adds the full-screen view ("Scope Only" = On): a black page with a large scope and an exit
    button; every control and the normal display are hidden while it is on.
Everything is drawn here from code (Pillow + numpy). Text uses Inter (SIL OFL), baked into PNGs.
"""
import copy, json, os, shutil, subprocess, sys, tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
SDK = os.path.dirname(os.path.dirname(PROJ))

W, H = 1280, 628
# ---- display geometry (must match src/ScopeOne.cpp) ----
GRID, EDGE = 21, 6
PERIM = 4 * EDGE + 4                               # + the 4 corners
PAIRS = PERIM * (PERIM - 1) // 2
TILE_FRAMES = PAIRS + 9                            # empty, 276 line pieces, the resting dot
CORR_FRAMES, METER_FRAMES, LEDS = 42, 24, 23
P_COLOUR, P_ONLY, P_SCOPE0 = 11, 15, 16
P_CORR = P_SCOPE0 + GRID * GRID
P_METER_L, P_METER_R, P_WARN, P_STYLE = P_CORR + 1, P_CORR + 2, P_CORR + 3, P_CORR + 4
STYLES = ["smooth", "bars"]
NORMAL = "IndexedEnabling/0/2/Parameter %d" % P_ONLY
FULL = "IndexedEnabling/1/2/Parameter %d" % P_ONLY

SX, SY, SS = 30, 58, 495            # scope screen
TILE = 23                           # tile pitch: whole pixels, so the opaque tiles leave no seams
TILE_IMG = TILE                     # tiles sit edge to edge on whole pixels (an overlap would darken the seams)
GX, GY, GS = SX + (SS - GRID * TILE) // 2, SY + (SS - GRID * TILE) // 2, GRID * TILE   # the tile square
CORR_BOX = (SX, 572, SS, 20)
METER_X = (542, 572)
METER_W, METER_H = 22, 496
WARN_BOX = (GX + GS - 104, GY + GS - 34, 96, 26)
CORR_LABEL = (GX + 54, GY + GS - 32, 90, 30)
LOGO_BOX = (510, 29, 104, 11)       # where the "SUN OF A PITCH" text was

# full-screen view
F_TILE = 28
FS = GRID * F_TILE                  # 588
FX, FY = (W - FS) // 2, (H - FS) // 2
F_WARN = (W - 120, H - 44, 96, 26)
F_CORR_LABEL = (64, H - 46, 90, 30)
F_EXIT = (W - 64, 16, 48, 40)
STYLE_BTN = (358, 20, 108, 28)       # line style button in the header (subtitle ends at x 342, logo starts at 510)
F_STYLE_BTN = (W - 184, 22, 108, 34)

COLOURS = [("Green", (57, 255, 20)), ("Yellow", (255, 236, 25)), ("Blue", (40, 160, 255)), ("White", (236, 242, 255))]

# ---- control grid ----
COL_X = [644 + i * 157 for i in range(4)]
ROW_Y = [52 + r * 141 for r in range(4)]
CELL_W, CELL_H = 150, 134
HEADINGS = ["LEVEL", "STEREO", "CHANNELS", "DISPLAY"]
SLOT_X = [23, 343, 663, 983]
SLOT_Y = [45, 196, 346, 497]
KNOB = (37, 30, 76, 76)
TOGGLE = (33, 42, 84, 44)
SEGS = [(6 + i * 35, 44, 33, 40) for i in range(4)]
NAME = (0, 5, CELL_W, 26)
VALUE = (0, 103, CELL_W, 28)

PANEL = (23, 23, 26)
FONT_DIR = "/usr/share/fonts/opentype/inter"


def font(size, weight="SemiBold"):
    return ImageFont.truetype(os.path.join(FONT_DIR, "Inter-%s.otf" % weight), size)


def bounds(b):
    return " ".join(("%d" % v) if abs(v - round(v)) < 1e-6 else ("%.3f" % v) for v in b)


# ============================================================ drawing helpers
CORNERS = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]       # 20 TL, 21 TR, 22 BR, 23 BL
CORNER_EDGES = [{0, 3}, {0, 1}, {1, 2}, {2, 3}]


def edge_point(i):
    """Edge point i of a tile in tile units (0..1): 0-4 top, 5-9 right, 10-14 bottom, 15-19 left, then corners."""
    if i >= 4 * EDGE:
        return CORNERS[i - 4 * EDGE]
    e, k = divmod(i, EDGE)
    t = (k + 0.5) / EDGE
    return [(t, 0.0), (1.0, t), (t, 1.0), (0.0, t)][e]


def edges_of(i):
    return CORNER_EDGES[i - 4 * EDGE] if i >= 4 * EDGE else {i // EDGE}


def tile_frames():
    """Black masks: frame 0 solid, then a see-through line piece for every pair of edge points (as the
    plugin numbers them), then the resting dot. The colour layer under the tiles shows through the
    line, so one strip serves every colour. The last three frames are the LED Bars
    style (LED off, on, bar end). Lines run on past their ends, so neighbouring tiles
    join without gaps or bright dots; a piece that leaves through the edge it came in by bends inwards."""
    k, PAD = 4, 10                     # the line is drawn on past the tile by PAD px, so the glow
    S = (TILE_IMG + 2 * PAD) * k       # stays even across the seams; cropped afterwards
    def px(pt):
        return (PAD + pt[0] * TILE) * k, (PAD + pt[1] * TILE) * k
    def finish(mask, hot=None, inten=None):
        core = np.asarray(mask, float) / 255.0
        if inten is None:
            glow = np.asarray(mask.filter(ImageFilter.GaussianBlur(1.3 * k)), float) / 255.0
            inten = np.clip(np.maximum(core, glow * 0.8) + 0.15 * glow, 0, 1)
        # white core: the pixel shows colour x g + white x h, i.e. colour x (1 - a) + grey x a
        h = 0.55 * (np.asarray(hot, float) / 255.0) * inten if hot is not None else np.zeros_like(inten)
        g = inten - h
        a = 1.0 - g
        wv = np.where(a > 1e-4, 255.0 * h / np.maximum(a, 1e-4), 0.0)
        rgba = np.dstack([wv, wv, wv, 255.0 * a]).clip(0, 255).astype(np.uint8)
        im = Image.fromarray(rgba, "RGBA").resize((TILE_IMG + 2 * PAD,) * 2, Image.LANCZOS)
        return im.crop((PAD, PAD, PAD + TILE_IMG, PAD + TILE_IMG))
    frames = [Image.new("RGBA", (TILE_IMG, TILE_IMG), (0, 0, 0, 255))]
    w = 1.8 * k
    bend = 0.35
    for a in range(PERIM):
        for b in range(a + 1, PERIM):
            mask = Image.new("L", (S, S), 0)
            d = ImageDraw.Draw(mask)
            p0, p1 = edge_point(a), edge_point(b)
            shared = edges_of(a) & edges_of(b)
            if shared:
                mx, my = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
                dist = abs(p1[0] - p0[0]) + abs(p1[1] - p0[1])
                nx, ny = [(0, 1), (-1, 0), (0, -1), (1, 0)][min(shared)]
                c = (mx + nx * dist * bend, my + ny * dist * bend)
                pts = [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * c[0] + t * t * p1[0],
                        (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * c[1] + t * t * p1[1]) for t in np.linspace(0, 1, 24)]
            else:
                pts = [p0, p1]
            P = [px(q) for q in pts]
            # extend both ends a little along the line, past the tile edge
            def ext(pa, pb):
                dx, dy = pa[0] - pb[0], pa[1] - pb[1]
                n = max(np.hypot(dx, dy), 1e-6)
                return (pa[0] + dx / n * PAD * k, pa[1] + dy / n * PAD * k)
            P = [ext(P[0], P[1])] + P + [ext(P[-1], P[-2])]
            d.line(P, fill=255, width=int(round(w)), joint="curve")
            frames.append(finish(mask))
    dot = Image.new("L", (S, S), 0)
    c = (PAD + TILE / 2) * k
    ImageDraw.Draw(dot).ellipse([c - 2.4 * k, c - 2.4 * k, c + 2.4 * k, c + 2.4 * k], fill=255)
    frames.append(finish(dot))
    for cxy in CORNERS:                                    # the line's edge where it passes a tile corner
        cap = Image.new("L", (S, S), 0)
        q = px(cxy)
        r = w * 0.6
        ImageDraw.Draw(cap).ellipse([q[0] - r, q[1] - r, q[0] + r, q[1] + r], fill=255)
        frames.append(finish(cap))
    # LED Bars: one LED per tile, a rounded square with a soft glow; off = a faint outline of it
    led = Image.new("L", (S, S), 0)
    o0, o1 = (PAD + 2.5) * k, (PAD + TILE - 2.5) * k
    ImageDraw.Draw(led).rounded_rectangle([o0, o0, o1, o1], radius=3.5 * k, fill=255)
    body = np.asarray(led, float) / 255.0
    halo = np.asarray(led.filter(ImageFilter.GaussianBlur(1.6 * k)), float) / 255.0
    hot = Image.new("L", (S, S), 0)
    i0, i1 = (PAD + 6) * k, (PAD + TILE - 6) * k
    ImageDraw.Draw(hot).rounded_rectangle([i0, i0, i1, i1], radius=2 * k, fill=255)
    hot = hot.filter(ImageFilter.GaussianBlur(1.5 * k))
    frames.append(finish(led, inten=0.13 * body))                                         # off
    frames.append(finish(led, inten=np.clip(np.maximum(body * 0.92, halo * 0.5), 0, 1)))   # on
    frames.append(finish(led, hot=hot, inten=np.clip(np.maximum(body, halo * 0.6), 0, 1)))  # bar end
    assert len(frames) == TILE_FRAMES
    return frames


def colour_strip():
    return strip([Image.new("RGBA", (4, 4), rgb + (255,)) for _, rgb in COLOURS])


def strip(frames):
    w, h = frames[0].size
    out = Image.new("RGBA", (w, h * len(frames)), (0, 0, 0, 0))
    for i, f in enumerate(frames):
        out.paste(f, (0, i * h))
    return out


def corr_frames():
    w, h = CORR_BOX[2], CORR_BOX[3]
    k = 3
    frames = [Image.new("RGBA", (w, h), (0, 0, 0, 0))]
    for f in range(1, CORR_FRAMES):
        c = -1.0 + 2.0 * (f - 1) / (CORR_FRAMES - 2)
        im = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        # red (-1) .. amber (0) .. green (+1)
        if c < 0:
            t = -c; rgb = (int(255), int(176 - 130 * t), int(30))
        else:
            t = c; rgb = (int(255 - 190 * t), int(176 + 74 * t), int(30 + 20 * t))
        cx = (w * k) / 2.0
        x = cx + c * (w * k / 2.0 - 4 * k)
        d.rectangle([min(cx, x), 6 * k, max(cx, x), (h - 6) * k], fill=rgb + (150,))
        d.rounded_rectangle([x - 2.5 * k, 2 * k, x + 2.5 * k, (h - 2) * k], radius=2 * k, fill=(255, 255, 255, 255))
        im = im.resize((w, h), Image.LANCZOS)
        glow = im.filter(ImageFilter.GaussianBlur(2.5))
        frames.append(Image.alpha_composite(glow, im))
    return frames


def led_colour(i):
    return (255, 48, 40) if i >= 21 else ((255, 206, 30) if i >= 17 else (60, 235, 90))


def meter_frames():
    k = 4
    iw, ih = METER_W // 2, METER_H // 2         # 11 x 248, scaled 2x on the MPC
    pitch = ih * k / LEDS
    frames = []
    for lit in range(METER_FRAMES):
        im = Image.new("RGBA", (iw * k, ih * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        for i in range(1, LEDS + 1):
            y1 = ih * k - (i - 1) * pitch - 0.9 * k
            y0 = y1 - pitch + 1.8 * k
            r, g, b = led_colour(i)
            col = (r, g, b, 255) if i <= lit else (int(r * 0.16) + 10, int(g * 0.16) + 10, int(b * 0.16) + 10, 255)
            d.rounded_rectangle([1.0 * k, y0, iw * k - 1.0 * k, y1], radius=1.0 * k, fill=col)
        frames.append(im.resize((iw, ih), Image.LANCZOS))
    return frames


def warn_frames():
    w, h = WARN_BOX[2], WARN_BOX[3]
    out = []
    for on in (0, 1):
        im = Image.new("RGBA", (w * 3, h * 3), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        col = (255, 44, 44, 255) if on else (70, 22, 22, 255)
        d.rounded_rectangle([3, 3, w * 3 - 3, h * 3 - 3], radius=12, outline=col, width=5)
        d.text((w * 1.5, h * 1.5), "PHASE", font=font(42, "Bold"), fill=col, anchor="mm")
        im = im.resize((w, h), Image.LANCZOS)
        if on:
            im = Image.alpha_composite(im.filter(ImageFilter.GaussianBlur(3)), im)
        out.append(im)
    return out


def knob_strip(bipolar):
    n, s, k = 127, KNOB[2], 4
    S = s * k
    frames = []
    base = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(base)
    c = S / 2
    # value track
    d.arc([5 * k, 5 * k, S - 5 * k, S - 5 * k], 135, 405, fill=(44, 44, 50, 255), width=int(3.2 * k))
    # body: knurled ring + dark cap with a soft top light
    d.ellipse([12 * k, 12 * k, S - 12 * k, S - 12 * k], fill=(14, 14, 16, 255))
    r_out = c - 13 * k
    for a in range(0, 360, 6):
        t = np.radians(a)
        d.line([c + np.cos(t) * (r_out - 3 * k), c + np.sin(t) * (r_out - 3 * k), c + np.cos(t) * r_out, c + np.sin(t) * r_out], fill=(58, 58, 64, 255), width=k)
    cap = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    yy, xx = np.mgrid[0:S, 0:S].astype(float)
    rr = np.hypot(xx - c, yy - c)
    rc = r_out - 4.5 * k
    shade = 42 + 22 * np.clip(1 - np.hypot(xx - c, yy - (c - rc * 0.6)) / (rc * 1.6), 0, 1)
    arr = np.dstack([shade, shade, shade * 1.06, (rr < rc) * 255.0]).clip(0, 255).astype(np.uint8)
    cap = Image.fromarray(arr, "RGBA")
    base = Image.alpha_composite(base, cap)
    d = ImageDraw.Draw(base)
    d.ellipse([c - rc, c - rc, c + rc, c + rc], outline=(74, 74, 80, 255), width=k)
    for f in range(n):
        v = f / (n - 1)
        im = base.copy()
        d = ImageDraw.Draw(im)
        ang = 135 + 270 * v
        if bipolar:
            a0, a1 = (270, ang) if ang >= 270 else (ang, 270)
        else:
            a0, a1 = 135, ang
        if a1 - a0 > 0.5:
            d.arc([5 * k, 5 * k, S - 5 * k, S - 5 * k], a0, a1, fill=(232, 232, 236, 255), width=int(3.2 * k))
        t = np.radians(ang)
        d.line([c + np.cos(t) * rc * 0.25, c + np.sin(t) * rc * 0.25, c + np.cos(t) * (rc - 2 * k), c + np.sin(t) * (rc - 2 * k)], fill=(245, 245, 248, 255), width=int(2.6 * k))
        frames.append(im.resize((s, s), Image.LANCZOS))
    return strip(frames)


def toggle_images(on_rgb):
    w, h, k = TOGGLE[2], TOGGLE[3], 4
    out = {}
    for state in ("off", "on"):
        im = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle([k, k, w * k - k, h * k - k], radius=9 * k, fill=(36, 36, 40, 255), outline=(62, 62, 68, 255), width=k)
        d.rounded_rectangle([4 * k, 4 * k, w * k - 4 * k, h * k - 4 * k], radius=7 * k, fill=(28, 28, 31, 255))
        cx, cy, r = w * k / 2, h * k / 2, 5.5 * k
        if state == "on":
            r_, g_, b_ = on_rgb
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(r_, g_, b_, 255))
            d.ellipse([cx - r * 0.45, cy - r * 0.55, cx + r * 0.25, cy - r * 0.05], fill=(255, 255, 255, 170))
        else:
            d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(48, 48, 52, 255), outline=(70, 70, 76, 255), width=k)
        im = im.resize((w, h), Image.LANCZOS)
        if state == "on":
            g = Image.new("RGBA", (w, h), (0, 0, 0, 0))
            ImageDraw.Draw(g).ellipse([w / 2 - 11, h / 2 - 11, w / 2 + 11, h / 2 + 11], fill=on_rgb + (120,))
            g = g.filter(ImageFilter.GaussianBlur(5))
            im = Image.alpha_composite(im, g)
            im2 = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
            ImageDraw.Draw(im2).ellipse([cx - r, cy - r, cx + r, cy + r], fill=on_rgb + (255,))
            im = Image.alpha_composite(im, im2.resize((w, h), Image.LANCZOS))
        out[state] = im
    return out


def seg_image(on, caption=None, swatch=None):
    w, h, k = SEGS[0][2], SEGS[0][3], 4
    im = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    fill = (58, 58, 64, 255) if on else (30, 30, 34, 255)
    edge = (200, 200, 206, 255) if on else (60, 60, 66, 255)
    d.rounded_rectangle([k, k, w * k - k, h * k - k], radius=6 * k, fill=fill, outline=edge, width=k)
    if caption:
        d.text((w * k / 2, h * k / 2 + k), caption, font=font(14 * k, "Bold"), fill=(250, 250, 252, 255) if on else (130, 130, 138, 255), anchor="mm")
    if swatch:
        r = 9 * k
        cx, cy = w * k / 2, h * k / 2
        col = swatch if on else tuple(int(v * 0.45) for v in swatch)
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=col + (255,))
    im = im.resize((w, h), Image.LANCZOS)
    if swatch and on:
        g = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        ImageDraw.Draw(g).ellipse([w / 2 - 12, h / 2 - 12, w / 2 + 12, h / 2 + 12], fill=swatch + (140,))
        im = Image.alpha_composite(g.filter(ImageFilter.GaussianBlur(4)), im)
    return im


# ============================================================ the page
def logo(w, h, rgb):
    im = Image.open(os.path.join(HERE, "sun_of_a_pitch_logo.png")).convert("RGBA")
    im = im.resize((w, h), Image.LANCZOS)
    a = np.array(im)
    a[..., 0], a[..., 1], a[..., 2] = rgb
    return Image.fromarray(a, "RGBA")


def graticule(sx, sy, ss):
    """Thin cross (M / S) and diagonals (L / R) on the black screen, in the spirit of a plain phase scope."""
    k = 3
    big = Image.new("RGBA", (W * k, H * k), (0, 0, 0, 0))
    g = ImageDraw.Draw(big)
    cx, cy = (sx + ss / 2) * k, (sy + ss / 2) * k
    r = ss / 2 * k
    g.line([cx, cy - r, cx, cy + r], fill=(128, 128, 134, 140), width=k)
    g.line([cx - r, cy, cx + r, cy], fill=(128, 128, 134, 140), width=k)
    g.line([cx - r, cy - r, cx + r, cy + r], fill=(100, 100, 106, 110), width=k)
    g.line([cx - r, cy + r, cx + r, cy - r], fill=(100, 100, 106, 110), width=k)
    for i in range(1, 5):                                     # small ticks on the M / S axes
        for sgn in (-1, 1):
            t = sgn * i * r / 5
            g.line([cx - 4 * k, cy + t, cx + 4 * k, cy + t], fill=(128, 128, 134, 140), width=k)
            g.line([cx + t, cy - 4 * k, cx + t, cy + 4 * k], fill=(128, 128, 134, 140), width=k)
    big = big.resize((W, H), Image.LANCZOS)
    g = ImageDraw.Draw(big)
    f, lab = font(14, "SemiBold"), (100, 100, 108, 255)
    g.text((sx + ss / 2 + 12, sy + 14), "M", font=f, fill=lab, anchor="lm")
    g.text((sx + 22, sy + 14), "L", font=f, fill=lab, anchor="mm")
    g.text((sx + ss - 22, sy + 14), "R", font=f, fill=lab, anchor="mm")
    g.text((sx + 14, sy + ss / 2 - 13), "S", font=f, fill=lab, anchor="mm")
    g.text((sx + ss - 14, sy + ss / 2 - 13), "S", font=f, fill=lab, anchor="mm")
    return big.crop((sx, sy, sx + ss, sy + ss))


def full_screen_bg():
    img = Image.new("RGBA", (W, H), (0, 0, 0, 255))
    ImageDraw.Draw(img).text((24, H - 31), "CORR", font=font(12, "SemiBold"), fill=(80, 82, 88, 255), anchor="lm")
    return img


def exit_images():
    w, h, k = F_EXIT[2], F_EXIT[3], 4
    out = {}
    for state, col in (("off", (120, 120, 128)), ("on", (220, 220, 226))):
        im = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle([k, k, w * k - k, h * k - k], radius=8 * k, fill=(22, 22, 25, 255), outline=(60, 60, 66, 255), width=k)
        cx, cy, a, b = w * k / 2, h * k / 2, 9 * k, 4 * k
        for sx_, sy_ in ((-1, -1), (1, -1), (-1, 1), (1, 1)):   # four corner arrows pointing inwards
            x0, y0 = cx + sx_ * a, cy + sy_ * (a - 2 * k)
            d.line([x0, y0, x0 - sx_ * b, y0 - sy_ * b], fill=col + (255,), width=int(2.2 * k))
            d.line([x0 - sx_ * b, y0 - sy_ * b - sy_ * 0, x0 - sx_ * b, y0 - sy_ * b + sy_ * b], fill=col + (255,), width=int(2.2 * k))
            d.line([x0 - sx_ * b, y0 - sy_ * b, x0 - sx_ * b + sx_ * b, y0 - sy_ * b], fill=col + (255,), width=int(2.2 * k))
        out[state] = im.resize((w, h), Image.LANCZOS)
    return out


def background():
    rng = np.random.default_rng(7)
    base = np.ones((H, W, 3)) * np.array(PANEL, float)
    yy, xx = np.mgrid[0:H, 0:W].astype(float)
    base *= (1.0 + 0.10 * np.exp(-((xx - 900) ** 2 + (yy - 120) ** 2) / (2 * 520.0 ** 2)))[..., None]
    base += rng.normal(0, 1.1, (H, W))[..., None]
    img = Image.fromarray(base.clip(0, 255).astype(np.uint8), "RGB").convert("RGBA")
    d = ImageDraw.Draw(img)

    # display bezel
    d.rounded_rectangle([12, 10, 630, 618], radius=14, fill=(12, 12, 13), outline=(44, 44, 48), width=2)
    d.rounded_rectangle([15, 13, 627, 615], radius=12, outline=(6, 6, 7), width=1)
    d.text((SX, 33), "SCOPE ONE", font=font(24, "Bold"), fill=(232, 232, 236), anchor="lm")
    d.text((SX + 160, 34), "STEREO SCOPE & UTILITY", font=font(12, "Medium"), fill=(110, 110, 118), anchor="lm")
    img.alpha_composite(logo(LOGO_BOX[2], LOGO_BOX[3], (214, 214, 220)), (LOGO_BOX[0], LOGO_BOX[1]))

    # screen
    d.rounded_rectangle([SX - 6, SY - 6, SX + SS + 6, SY + SS + 6], radius=14, fill=(0, 0, 0), outline=(34, 34, 38), width=2)
    d = ImageDraw.Draw(img)

    # correlation track
    x0, y0, w, h = CORR_BOX
    d.rounded_rectangle([x0 - 6, y0 - 4, x0 + w + 6, y0 + h + 4], radius=6, fill=(0, 0, 0), outline=(34, 34, 38), width=2)
    for i, txt in enumerate(["-1", "-0.5", "0", "+0.5", "+1"]):
        x = x0 + 4 + i * (w - 8) / 4
        d.line([x, y0 + 1, x, y0 + 4], fill=(70, 72, 78))
        d.line([x, y0 + h - 4, x, y0 + h - 1], fill=(70, 72, 78))
        d.text((x, y0 + h + 15), txt, font=font(11, "Medium"), fill=(110, 112, 120), anchor="mm")
    d.rectangle([x0 + 4, y0 + h / 2 - 0.5, x0 + w - 4, y0 + h / 2 + 0.5], fill=(26, 27, 30))
    d.text((x0 + 4 + (w - 8) / 8, y0 + h + 15), "OUT OF PHASE", font=font(9, "SemiBold"), fill=(120, 52, 52), anchor="mm")
    d.text((x0 + 4 + 7 * (w - 8) / 8, y0 + h + 15), "MONO", font=font(9, "SemiBold"), fill=(60, 120, 70), anchor="mm")

    # meters
    for k, x in enumerate(METER_X):
        d.rounded_rectangle([x - 3, SY - 3, x + METER_W + 3, SY + METER_H + 3], radius=4, fill=(0, 0, 0), outline=(34, 34, 38), width=1)
        d.text((x + METER_W / 2, SY + METER_H + 14), "LR"[k], font=font(13, "Bold"), fill=(150, 150, 158), anchor="mm")
    pitch = METER_H / LEDS
    for i, txt in ((23, "+6"), (21, "0"), (19, "-6"), (17, "-12"), (13, "-24"), (9, "-36"), (5, "-48"), (1, "-60")):
        y = SY + METER_H - (i - 0.5) * pitch
        d.text((626, y), txt, font=font(9, "Medium"), fill=(110, 112, 120), anchor="rm")
    return img


def page_image(bg, cells):
    img = bg.copy()
    d = ImageDraw.Draw(img)
    for col in range(4):
        x = COL_X[col]
        d.text((x + CELL_W / 2, 30), HEADINGS[col], font=font(14, "Bold"), fill=(150, 150, 158), anchor="mm")
        d.line([x + 8, 44, x + CELL_W - 8, 44], fill=(46, 46, 52), width=1)
    for col, row in cells:
        x, y = COL_X[col], ROW_Y[row]
        d.rounded_rectangle([x, y, x + CELL_W, y + CELL_H], radius=10, fill=(29, 29, 33), outline=(40, 40, 45), width=1)
    return img


# ============================================================ TUI
def bounds_data(box, enables=(), focus="No"):
    b = {"version": 1, "acceptsHWFocus": focus, "showWhenDataModelInvalid": "Show", "whenVisible": "Always",
         "boundsType": "Absolute", "bounds": bounds(box)}
    if enables:
        b["version"] = 2
        b["additionalInvalidatingHandles"] = list(enables)
    return b


def image_entry(name, img, nframes, param, box, enables=()):
    data = {"version": 2, "imageType": "FilmStrip", "colour": "0", "image": img, "numFrames": nframes, "handleName": "Data"}
    return {"version": 2, "componentData": {"version": 1, "name": name, "type": "Image", "data": data},
            "handle remapping": {"version": 1, "map": [{"key": "Data", "value": "Parameter %d" % param}]},
            "bounds": bounds_data(box, enables)}


def still_entry(name, img, box, enables=()):
    return {"version": 2, "componentData": {"version": 1, "name": name, "type": "Image",
                                            "data": {"version": 2, "imageType": "Regular", "colour": "0", "image": img}},
            "handle remapping": {"version": 1, "map": []}, "bounds": bounds_data(box, enables)}


def value_entry(name, param, box, style, enables=()):
    return {"version": 2, "componentData": {"version": 1, "name": name, "type": "Label",
                                            "data": {"version": 1, "textStyle": style, "type": "Value", "handleName": "Data"}},
            "handle remapping": {"version": 1, "map": [{"key": "Data", "value": "Parameter %d" % param}]},
            "bounds": bounds_data(box, enables)}


def tiles(prefix, x0, y0, tile, mode):
    """The colour layer, the tiles over it, then the graticule overlay."""
    L = [image_entry(prefix + " colour", "colour.png", len(COLOURS), P_COLOUR, (x0, y0, GRID * tile, GRID * tile), (mode,))]
    over = tile * TILE_IMG / TILE
    for t in range(GRID * GRID):     # the plugin picks each tile's frame for both styles
        r, c = divmod(t, GRID)
        L.append(image_entry("%s %d" % (prefix, t), "tile.png", TILE_FRAMES, P_SCOPE0 + t,
                             (x0 + c * tile, y0 + r * tile, over, over), (mode,)))
    L.append(still_entry(prefix + " graticule", "graticule_%s.png" % prefix, (x0, y0, GRID * tile, GRID * tile), (mode,)))
    return L


def display_layers(value_style):
    st = copy.deepcopy(value_style)
    st["font"]["height"] = 20.0
    st["colour"] = "ffb4b6bc"
    st["justification"] = "left"
    L = tiles("scope", GX, GY, TILE, NORMAL)
    L.append(image_entry("correlation", "corr.png", CORR_FRAMES, P_CORR, CORR_BOX, (NORMAL,)))
    for k, x in enumerate(METER_X):
        L.append(image_entry("meter " + "LR"[k], "meter.png", METER_FRAMES, P_METER_L + k, (x, SY, METER_W, METER_H), (NORMAL,)))
    L.append(image_entry("phase warning", "warn.png", 2, P_WARN, WARN_BOX, (NORMAL,)))
    L.append(value_entry("correlation value", P_CORR, CORR_LABEL, st, (NORMAL,)))
    # full-screen view: an opaque black page over everything, the big scope, lamp, readout and exit
    L.append(still_entry("full screen", "full_screen.png", (0, 0, W, H), (FULL,)))
    L += tiles("full", FX, FY, F_TILE, FULL)
    L.append(image_entry("full phase warning", "warn.png", 2, P_WARN, F_WARN, (FULL,)))
    L.append(value_entry("full correlation value", P_CORR, F_CORR_LABEL, st, (FULL,)))
    L.append({"version": 2, "componentData": {"version": 1, "name": "exit full screen", "type": "Button",
                                              "data": {"version": 2, "onImage": "exit_on.png", "offImage": "exit_off.png", "buttonId": 1,
                                                       "numButtonsInGroup": 1, "handleName": "Data", "gestureBehaviour": "Instant"}},
              "handle remapping": {"version": 1, "map": [{"key": "Data", "value": "Parameter %d" % P_ONLY}]},
              "bounds": bounds_data(F_EXIT, (FULL,))})
    for name, box, mode in (("line style", STYLE_BTN, NORMAL), ("full line style", F_STYLE_BTN, FULL)):
        L.append({"version": 2, "componentData": {"version": 1, "name": name, "type": "Button",
                                                  "data": {"version": 2, "onImage": "style_bars.png", "offImage": "style_smooth.png", "buttonId": 1,
                                                           "numButtonsInGroup": 1, "handleName": "Data", "gestureBehaviour": "Instant"}},
                  "handle remapping": {"version": 1, "map": [{"key": "Data", "value": "Parameter %d" % P_STYLE}]},
                  "bounds": bounds_data(box, (mode,))})
    return L


def style_images():
    """The line style button: shows the current style, a tap switches to the other one."""
    w, h, k = F_STYLE_BTN[2], F_STYLE_BTN[3], 4
    out = {}
    for style in STYLES:
        im = Image.new("RGBA", (w * k, h * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(im)
        d.rounded_rectangle([k, k, w * k - k, h * k - k], radius=8 * k, fill=(22, 22, 25, 255), outline=(60, 60, 66, 255), width=k)
        x0, y0 = 12 * k, h * k / 2
        if style == "smooth":        # a thin curve
            pts = [(x0 + t * 22 * k, y0 + 5 * k * np.sin(t * np.pi * 2)) for t in np.linspace(0, 1, 30)]
            d.line(pts, fill=(220, 220, 226, 255), width=int(1.6 * k), joint="curve")
        else:                        # three little LED bars
            for i, hgt in enumerate((3, 5, 2)):
                for j in range(hgt):
                    bx, by = x0 + i * 8 * k, y0 + 7 * k - j * 3 * k
                    d.rounded_rectangle([bx, by - 2 * k, bx + 6 * k, by], radius=k, fill=(220, 220, 226, 255))
        d.text((40 * k, y0), {"smooth": "SMOOTH", "bars": "LED BARS"}[style], font=font(13 * k, "SemiBold"), fill=(200, 200, 206, 255), anchor="lm")
        out[style] = im.resize((w, h), Image.LANCZOS)
    return out


def restyle_label(c, box, size, colour):
    c["bounds"]["bounds"] = bounds(box)
    st = c["componentData"]["data"]["textStyle"]
    st["justification"] = "horizontallyCentred verticallyCentred"
    st["font"]["height"] = size
    st["colour"] = colour


def value_label_from(knob_def):
    for c in knob_def["value"]["componentsData"]:
        if c["componentData"]["name"] == "value":
            return copy.deepcopy(c)
    raise SystemExit("no value label in the knob definition")


def fix_defs(tui):
    defs = tui["pageData"]["componentDefinitions"]["localComponentDefinitions"]
    by = {d["key"]: d for d in defs}
    value_proto = value_label_from(by["knobUni"])
    for d in defs:
        key, comps = d["key"], d["value"]["componentsData"]
        if "overlay" in key or key == "sliderWithFocus":
            continue
        has_value = False
        for c in comps:
            n, t = c["componentData"]["name"], c["componentData"]["type"]
            if n == "focus":
                c["bounds"]["bounds"] = bounds((0, 0, CELL_W, CELL_H))
                c["componentData"]["data"]["outlineColour"] = "ffd8d8dc"
                c["componentData"]["data"]["backgroundColour"] = "14ffffff"
            elif n == "name":
                restyle_label(c, NAME, 19.0, "ff9a9aa2")
            elif n == "value":
                restyle_label(c, VALUE, 21.0, "ffeeeef2"); has_value = True
            elif n == "knob":
                c["bounds"]["bounds"] = bounds(KNOB)
            elif t == "Button" and n == "toggle":
                c["bounds"]["bounds"] = bounds(TOGGLE)
            elif n.startswith("seg "):
                c["bounds"]["bounds"] = bounds(SEGS[int(n.split()[1])])
        if key.startswith("radio") and not has_value:
            v = copy.deepcopy(value_proto)
            restyle_label(v, VALUE, 21.0, "ffeeeef2")
            comps.append(v)
    # variants: toggles with a red / amber LED, the Channels and Colour segment sets
    def clone(src, new, fn):
        d = copy.deepcopy(by[src]); d["key"] = new
        for c in d["value"]["componentsData"]:
            fn(c)
        defs.append(d)

    def toggle_imgs(prefix):
        def fn(c):
            if c["componentData"]["type"] == "Button":
                c["componentData"]["data"]["onImage"] = prefix + "_on.png"
                c["componentData"]["data"]["offImage"] = prefix + "_off.png"
        return fn

    def seg_imgs(prefix):
        def fn(c):
            n = c["componentData"]["name"]
            if n.startswith("seg "):
                i = int(n.split()[1])
                c["componentData"]["data"]["onImage"] = "%s%d_on.png" % (prefix, i)
                c["componentData"]["data"]["offImage"] = "%s%d_off.png" % (prefix, i)
        return fn
    clone("toggle", "toggleMute", toggle_imgs("toggle_mute"))
    clone("toggle", "togglePhase", toggle_imgs("toggle_phase"))
    clone("radio4", "radioChannels", seg_imgs("seg_ch"))
    clone("radio4", "radioColour", seg_imgs("seg_col"))


TYPE_FIX = {"Mute": "toggleMute", "Phase L": "togglePhase", "Phase R": "togglePhase", "Channels": "radioChannels", "Colour": "radioColour"}


def main():
    params = os.path.join(PROJ, "build", "params.json")
    if not os.path.exists(params):
        sys.exit('run tools/build.py "plugins/Scope One" first (needs build/params.json)')
    tmp = tempfile.mkdtemp()
    subprocess.check_call([sys.executable, os.path.join(SDK, "tools", "gen_ui.py"), "--params", params, "--ui", os.path.join(PROJ, "ui.json"),
                           "--out", tmp, "--quiet"])
    tui = json.load(open(os.path.join(tmp, "TUI.json")))
    qlinks = json.load(open(os.path.join(tmp, "Q-Links.json")))
    out = os.path.join(PROJ, "skins")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)

    knob_def = next(d for d in tui["pageData"]["componentDefinitions"]["localComponentDefinitions"] if d["key"] == "knobUni")
    value_style = value_label_from(knob_def)["componentData"]["data"]["textStyle"]
    fix_defs(tui)
    print("drawing the panel ...")
    bg = background()
    layers = display_layers(value_style)
    for tab in tui["pageData"]["tabs"]:
        comps = tab["componentDefinition"]["componentsData"]
        new, cells, cols = [], [], {}
        for c in comps:
            cd = c["componentData"]
            if cd["type"] == "Label" and " seg " in cd["name"]:
                continue                                    # captions are baked into the segment images
            x, y, w, h = [float(v) for v in c["bounds"]["bounds"].split()]
            col = min(range(4), key=lambda i: abs(SLOT_X[i] - x))
            row = min(range(4), key=lambda i: abs(SLOT_Y[i] - y))
            c["bounds"]["bounds"] = bounds((COL_X[col], ROW_Y[row], CELL_W, CELL_H))
            cd["type"] = TYPE_FIX.get(cd["name"], cd["type"])
            c["bounds"]["version"] = 2
            c["bounds"]["additionalInvalidatingHandles"] = [NORMAL]
            cells.append((col, row))
            cols.setdefault(col, []).append(row)
            new.append(c)
        tab["componentDefinition"]["componentsData"] = copy.deepcopy(layers) + new
        img = "page_%s.png" % tab["tabName"].lower()
        for k in ("focussed", "unfocussed"):
            tab["componentDefinition"]["backgroundData"][k]["image"] = img
            tab["componentDefinition"]["backgroundData"][k]["colour"] = "ff17171a"
        rects = []
        for col in range(4):
            if col not in cols:
                rects.append("0 0 0 0"); continue
            r0, r1 = min(cols[col]), max(cols[col])
            y0 = ROW_Y[r0] - 4
            y1 = ROW_Y[r1] + CELL_H + 4
            rects.append(bounds((COL_X[col] - 4, y0, CELL_W + 8, y1 - y0)))
        tab["qlinkBoundsData"] = rects
        page_image(bg, cells).convert("RGB").save(os.path.join(out, img), optimize=True)

    # drop definitions no control uses any more (they would reference kit images)
    used_types = {c["componentData"]["type"] for t in tui["pageData"]["tabs"] for c in t["componentDefinition"]["componentsData"]}
    defs = tui["pageData"]["componentDefinitions"]["localComponentDefinitions"]
    defs[:] = [d for d in defs if "overlay" in d["key"] or d["key"] in used_types]

    # Program-mode Q-Links: only the 15 controls (16 would be a hidden display value)
    pm = qlinks.get("Program Mode Q-Links", {})
    for k in list(pm):
        if pm[k] >= P_SCOPE0:
            pm[k] = -1

    print("drawing the display strips ...")
    strip(tile_frames()).save(os.path.join(out, "tile.png"), optimize=True)
    for style, im in style_images().items():
        im.save(os.path.join(out, "style_%s.png" % style))
    colour_strip().save(os.path.join(out, "colour.png"))
    sg = graticule(GX, GY, GS)
    ImageDraw.Draw(sg).text((12, GS - 16), "CORR", font=font(11, "SemiBold"), fill=(80, 82, 88, 255), anchor="lm")
    sg.save(os.path.join(out, "graticule_scope.png"), optimize=True)
    graticule(FX, FY, FS).save(os.path.join(out, "graticule_full.png"), optimize=True)
    full_screen_bg().convert("RGB").save(os.path.join(out, "full_screen.png"), optimize=True)
    for st_, im in exit_images().items():
        im.save(os.path.join(out, "exit_%s.png" % st_))
    strip(corr_frames()).save(os.path.join(out, "corr.png"), optimize=True)
    strip(meter_frames()).save(os.path.join(out, "meter.png"), optimize=True)
    strip(warn_frames()).save(os.path.join(out, "warn.png"), optimize=True)

    print("drawing the controls ...")
    knob_strip(False).save(os.path.join(out, "knob_uni.png"), optimize=True)
    knob_strip(True).save(os.path.join(out, "knob_bi.png"), optimize=True)
    for prefix, rgb in (("toggle", (236, 244, 255)), ("toggle_mute", (255, 52, 44)), ("toggle_phase", (255, 170, 30))):
        for st, im in toggle_images(rgb).items():
            im.save(os.path.join(out, "%s_%s.png" % (prefix, st)))
    for i, cap in enumerate(["ST", "L", "R", "SW"]):
        seg_image(True, caption=cap).save(os.path.join(out, "seg_ch%d_on.png" % i))
        seg_image(False, caption=cap).save(os.path.join(out, "seg_ch%d_off.png" % i))
    for i, (_, rgb) in enumerate(COLOURS):
        seg_image(True, swatch=rgb).save(os.path.join(out, "seg_col%d_on.png" % i))
        seg_image(False, swatch=rgb).save(os.path.join(out, "seg_col%d_off.png" % i))

    # images the kit would have copied but the skin no longer uses
    with open(os.path.join(out, "TUI.json"), "w") as f:
        json.dump(tui, f, indent=1)
    with open(os.path.join(out, "Q-Links.json"), "w") as f:
        json.dump(qlinks, f, indent=1)
    s = json.dumps(tui)
    for fn in os.listdir(out):
        if fn.endswith(".png") and fn not in s:
            print("  unused:", fn)
    shutil.rmtree(tmp)
    print("wrote", out)


if __name__ == "__main__":
    main()
