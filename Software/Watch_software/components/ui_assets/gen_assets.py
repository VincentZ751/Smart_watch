#!/usr/bin/env python3
"""Generate anti-aliased font tables + round app icons for the ST7789 watch UI.

Usage: python3 -I gen_assets.py <font_dir> <out_dir>
Outputs ui_fonts.c, ui_icons.c, and preview PNGs.
Fonts: Inter (SIL Open Font License 1.1). Icons: original simple designs.
"""
import sys, os
from PIL import Image, ImageDraw, ImageFont

FONT_DIR, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)

# name, ttf, pixel size, charset, tabular digits
ASCII = [chr(c) for c in range(0x20, 0x7F)]
FONTS = [
    ("font_s14",  "Inter-Medium.ttf",          15, ASCII,                          False),
    ("font_m18",  "Inter-SemiBold.ttf",        19, ASCII,                          True),
    ("font_l24",  "Inter-SemiBold.ttf",        25, ASCII,                          True),
    ("font_xl40", "InterDisplay-SemiBold.ttf", 40, ASCII,                          True),
    ("font_num56","InterDisplay-Medium.ttf",   58, list(" .:-0123456789"),        True),
    ("font_time84","InterDisplay-Medium.ttf",  86, list(" :0123456789"),          True),
]
DEGREE = "°"  # stored in slot 0x7F

def c_ident_bytes(data, per_line=24):
    lines = []
    for i in range(0, len(data), per_line):
        lines.append("    " + ", ".join(f"0x{b:02X}" for b in data[i:i + per_line]) + ",")
    return "\n".join(lines)

def gen_font(name, ttf, size, charset, tabular):
    font = ImageFont.truetype(os.path.join(FONT_DIR, ttf), size)
    ascent, descent = font.getmetrics()
    chars = list(charset)
    first = min(ord(c) for c in chars)
    last = 0x7F if charset is ASCII else max(ord(c) for c in chars)
    digit_adv = max(font.getlength(d) for d in "0123456789")

    bitmap = bytearray()
    glyphs = []
    preview = Image.new("L", (int(len(chars) * size * 0.8) + 40, ascent + descent + 4), 0)
    px = 2
    for code in range(first, last + 1):
        ch = chr(code)
        if code == 0x7F:
            ch = DEGREE
        if ch not in charset and code != 0x7F:
            glyphs.append((0, 0, 0, 0, 0, 0))
            continue
        adv = font.getlength(ch)
        xshift = 0.0
        if tabular and ch in "0123456789":
            xshift = (digit_adv - adv) / 2.0
            adv = digit_adv
        bbox = font.getbbox(ch, anchor="la")
        if bbox[2] <= bbox[0] or bbox[3] <= bbox[1]:
            glyphs.append((0, 0, 0, 0, int(round(adv)), len(bitmap)))
            continue
        w, h = bbox[2] - bbox[0], bbox[3] - bbox[1]
        img = Image.new("L", (w, h), 0)
        ImageDraw.Draw(img).text((-bbox[0], -bbox[1]), ch, font=font, fill=255, anchor="la")
        preview.paste(img, (px + int(bbox[0] + xshift), 2 + bbox[1]))
        px += int(round(adv))
        off = len(bitmap)
        pix = [p >> 4 for p in img.get_flattened_data()]  # 8-bit -> 4-bit alpha
        if len(pix) % 2:
            pix.append(0)
        for i in range(0, len(pix), 2):
            bitmap.append((pix[i] << 4) | pix[i + 1])
        glyphs.append((w, h, int(round(bbox[0] + xshift)), bbox[1], int(round(adv)), off))
    preview.save(os.path.join(OUT, f"preview_{name}.png"))

    out = [f"// {name}: {ttf} @ {size}px, 4-bit anti-aliased. Inter (c) The Inter Project Authors, SIL OFL 1.1",
           f"static const uint8_t {name}_bitmap[{len(bitmap)}] = {{", c_ident_bytes(bitmap), "};",
           f"static const font_glyph_t {name}_glyphs[{len(glyphs)}] = {{"]
    for (w, h, xo, yo, adv, off) in glyphs:
        out.append(f"    {{ {w}, {h}, {xo}, {yo}, {adv}, {off} }},")
    out.append("};")
    out.append(f"const font_t {name} = {{ {name}_bitmap, {name}_glyphs, 0x{first:02X}, 0x{last:02X}, {ascent + descent}, {ascent} }};")
    return "\n".join(out), len(bitmap)

# ---------------------------------------------------------------- icons
SS = 4  # supersampling factor
def circle(d, cx, cy, r, **kw):
    d.ellipse([cx - r, cy - r, cx + r, cy + r], **kw)

def icon_timers(d, S):
    c = S / 2
    circle(d, c, c * 1.06, S * 0.26, outline="white", width=int(S * 0.055))
    d.rounded_rectangle([c - S * 0.05, c * 1.06 - S * 0.37, c + S * 0.05, c * 1.06 - S * 0.30], radius=S * 0.02, fill="white")
    d.line([c, c * 1.06, c + S * 0.10, c * 1.06 - S * 0.16], fill="white", width=int(S * 0.045))
    circle(d, c, c * 1.06, S * 0.04, fill="white")

def icon_ir(d, S):
    c = S / 2
    d.rounded_rectangle([c - S * 0.11, c - S * 0.12, c + S * 0.11, c + S * 0.30], radius=S * 0.06, fill="white")
    for (dx, dy) in [(0, -0.04), (-0.045, 0.07), (0.045, 0.07), (-0.045, 0.16), (0.045, 0.16)]:
        circle(d, c + S * dx, c + S * dy, S * 0.025, fill=(94, 92, 230))
    for k, r in enumerate([0.10, 0.17, 0.24]):
        d.arc([c - S * r, c - S * 0.20 - S * r, c + S * r, c - S * 0.20 + S * r], 225, 315, fill="white", width=int(S * 0.04))

def icon_compass(d, S):
    import math
    c = S / 2
    # Dial: 12 tick marks + a single bold arrow pointing north
    for i in range(12):
        a = i / 12 * 2 * math.pi
        r1, r2 = S * (0.24 if i % 3 else 0.21), S * 0.30
        d.line([c + r1 * math.sin(a), c - r1 * math.cos(a), c + r2 * math.sin(a), c - r2 * math.cos(a)],
               fill="white", width=int(S * (0.03 if i % 3 else 0.045)))
    d.polygon([(c, c - S * 0.17), (c + S * 0.10, c + S * 0.13), (c, c + S * 0.07), (c - S * 0.10, c + S * 0.13)], fill="white")

def icon_media(d, S):
    c = S / 2
    # Play triangle + pause bars (media remote)
    d.polygon([(c - S * 0.20, c - S * 0.15), (c + S * 0.04, c), (c - S * 0.20, c + S * 0.15)], fill="white")
    d.rounded_rectangle([c + S * 0.08, c - S * 0.15, c + S * 0.13, c + S * 0.15], radius=S * 0.015, fill="white")
    d.rounded_rectangle([c + S * 0.17, c - S * 0.15, c + S * 0.22, c + S * 0.15], radius=S * 0.015, fill="white")

def icon_settings(d, S):
    c = S / 2
    # Three slider controls
    for k, (y, knob) in enumerate([(-0.14, 0.08), (0.0, -0.09), (0.14, 0.03)]):
        d.rounded_rectangle([c - S * 0.22, c + S * y - S * 0.022, c + S * 0.22, c + S * y + S * 0.022], radius=S * 0.02, fill="white")
        circle(d, c + S * knob, c + S * y, S * 0.055, fill="white")
        circle(d, c + S * knob, c + S * y, S * 0.028, fill=(99, 99, 102))

def icon_alarm(d, S):
    import math
    c = S / 2
    cy = c + S * 0.03
    # Legs, bells, body ring, hands
    d.line([c - S * 0.17, cy + S * 0.17, c - S * 0.23, cy + S * 0.25], fill="white", width=int(S * 0.045))
    d.line([c + S * 0.17, cy + S * 0.17, c + S * 0.23, cy + S * 0.25], fill="white", width=int(S * 0.045))
    for sx in (-1, 1):
        d.pieslice([c + sx * S * 0.20 - S * 0.11, cy - S * 0.34, c + sx * S * 0.20 + S * 0.11, cy - S * 0.12],
                   200 if sx < 0 else 250, 290 if sx < 0 else 340, fill="white")
    circle(d, c, cy, S * 0.23, outline="white", width=int(S * 0.05))
    d.line([c, cy, c, cy - S * 0.13], fill="white", width=int(S * 0.045))
    d.line([c, cy, c + S * 0.09, cy + S * 0.05], fill="white", width=int(S * 0.045))
    circle(d, c, cy, S * 0.03, fill="white")

def icon_bell(d, S):
    c = S / 2
    d.chord([c - S * 0.20, c - S * 0.26, c + S * 0.20, c + S * 0.14], 180, 360, fill="white")
    d.polygon([(c - S * 0.20, c - S * 0.06), (c + S * 0.20, c - S * 0.06), (c + S * 0.26, c + S * 0.14), (c - S * 0.26, c + S * 0.14)], fill="white")
    d.rounded_rectangle([c - S * 0.28, c + S * 0.12, c + S * 0.28, c + S * 0.18], radius=S * 0.03, fill="white")
    circle(d, c, c + S * 0.24, S * 0.06, fill="white")
    circle(d, c, c - S * 0.28, S * 0.035, fill="white")

def icon_workout(d, S):
    c = S / 2
    d.rounded_rectangle([c - S * 0.20, c - S * 0.03, c + S * 0.20, c + S * 0.03], radius=S * 0.02, fill="white")
    for sx in (-1, 1):
        d.rounded_rectangle([c + sx * S * 0.20 - S * 0.04, c - S * 0.17, c + sx * S * 0.20 + S * 0.04, c + S * 0.17], radius=S * 0.025, fill="white")
        d.rounded_rectangle([c + sx * S * 0.29 - S * 0.03, c - S * 0.11, c + sx * S * 0.29 + S * 0.03, c + S * 0.11], radius=S * 0.02, fill="white")

def icon_camera(d, S):
    c = S / 2
    d.rounded_rectangle([c - S * 0.29, c - S * 0.15, c + S * 0.29, c + S * 0.21], radius=S * 0.06, fill="white")
    d.rounded_rectangle([c - S * 0.10, c - S * 0.23, c + S * 0.10, c - S * 0.12], radius=S * 0.03, fill="white")
    circle(d, c, c + S * 0.03, S * 0.12, fill=(10, 132, 255))
    circle(d, c, c + S * 0.03, S * 0.07, fill="white")

def icon_flashlight(d, S):
    c = S / 2
    ink = (40, 40, 40)
    d.polygon([(c - S * 0.15, c - S * 0.22), (c + S * 0.15, c - S * 0.22), (c + S * 0.08, c - S * 0.06), (c - S * 0.08, c - S * 0.06)], fill=ink)
    d.rounded_rectangle([c - S * 0.08, c - S * 0.07, c + S * 0.08, c + S * 0.30], radius=S * 0.03, fill=ink)
    circle(d, c, c + S * 0.06, S * 0.03, fill=(255, 204, 0))
    for (x1, y1, x2, y2) in [(-0.22, -0.30, -0.15, -0.26), (0.22, -0.30, 0.15, -0.26), (0, -0.36, 0, -0.29)]:
        d.line([c + S * x1, c + S * y1, c + S * x2, c + S * y2], fill=ink, width=int(S * 0.035))

def icon_snake(d, S):
    c = S / 2
    w = int(S * 0.09)
    pts = [(c - S * 0.24, c + S * 0.20), (c + S * 0.12, c + S * 0.20), (c + S * 0.12, c + S * 0.02),
           (c - S * 0.12, c + S * 0.02), (c - S * 0.12, c - S * 0.16), (c + S * 0.18, c - S * 0.16)]
    d.line(pts, fill="white", width=w, joint="curve")
    for (x, y) in [pts[0], pts[-1]]:
        circle(d, x, y, w / 2, fill="white")
    circle(d, pts[-1][0] + S * 0.04, pts[-1][1], S * 0.06, fill="white")
    circle(d, pts[-1][0] + S * 0.06, pts[-1][1] - S * 0.02, S * 0.018, fill=(48, 176, 199))
    d.rectangle([c + S * 0.14, c + S * 0.29, c + S * 0.20, c + S * 0.33], fill=(255, 69, 58))

ICONS = [
    ("icon_notifs",     (255, 69, 58),   icon_bell),
    ("icon_timers",     (255, 159, 10),  icon_timers),
    ("icon_alarm",      (255, 55, 95),   icon_alarm),
    ("icon_workout",    (48, 209, 88),   icon_workout),
    ("icon_media",      (191, 90, 242),  icon_media),
    ("icon_camera",     (10, 132, 255),  icon_camera),
    ("icon_ir",         (94, 92, 230),   icon_ir),
    ("icon_flashlight", (255, 204, 0),   icon_flashlight),
    ("icon_snake",      (48, 176, 199),  icon_snake),
    ("icon_settings",   (99, 99, 102),   icon_settings),
]
SIZES = [("grid", 52, 1.0), ("big", 104, 1.0)]
BIG_ONLY = {"icon_media"}   # Only the Media app still uses a 104 px icon

def rgb565_swapped(r, g, b):
    v = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return ((v & 0xFF) << 8) | (v >> 8)  # byte-swapped for the SPI panel

def gen_icons():
    out, total = [], 0
    sheet = Image.new("RGB", (len(ICONS) * 110, 170), "black")
    for i, (name, color, fn) in enumerate(ICONS):
        for sname, size, bright in SIZES:
            if sname == "big" and name not in BIG_ONLY:
                continue
            S = size * SS
            img = Image.new("RGB", (S, S), "black")
            d = ImageDraw.Draw(img)
            circle(d, S / 2, S / 2, S / 2 - SS, fill=color)
            fn(d, S)
            img = img.resize((size, size), Image.LANCZOS)
            if bright != 1.0:
                img = img.point(lambda v: int(v * bright))
            sheet.paste(img, (i * 110, 0 if sname == "big" else 110))
            vals = [rgb565_swapped(*p) for p in img.get_flattened_data()]
            total += len(vals) * 2
            out.append(f"static const uint16_t {name}_{sname}_px[{len(vals)}] = {{")
            for k in range(0, len(vals), 16):
                out.append("    " + ", ".join(f"0x{v:04X}" for v in vals[k:k + 16]) + ",")
            out.append("};")
            out.append(f"const ui_image_t {name}_{sname} = {{ {size}, {size}, {name}_{sname}_px }};")
    sheet.save(os.path.join(OUT, "preview_icons.png"))
    return "\n".join(out), total

CARD = (28, 28, 30)
def glyph_bell(d, S):
    icon_bell(d, S)
def glyph_alarm(d, S):
    icon_alarm(d, S)
def glyph_timer(d, S):
    icon_timers(d, S)
GLYPHS = [("glyph_bell", glyph_bell), ("glyph_alarm", glyph_alarm), ("glyph_timer", glyph_timer)]

def gen_glyphs(size=22):
    out = []
    for name, fn in GLYPHS:
        S = size * SS * 2   # Draw the glyph larger than the circle so it fills the 22 px box
        img = Image.new("RGB", (S, S), CARD)
        fn(ImageDraw.Draw(img), S)
        img = img.crop((S * 0.16, S * 0.14, S * 0.84, S * 0.82)).resize((size, size), Image.LANCZOS)
        vals = [rgb565_swapped(*p) for p in img.get_flattened_data()]
        out.append(f"static const uint16_t {name}_px[{len(vals)}] = {{")
        for k in range(0, len(vals), 16):
            out.append("    " + ", ".join(f"0x{v:04X}" for v in vals[k:k + 16]) + ",")
        out.append("};")
        out.append(f"const ui_image_t {name} = {{ {size}, {size}, {name}_px }};")
        img.resize((size * 4, size * 4)).save(os.path.join(OUT, f"preview_{name}.png"))
    return "\n".join(out)

if __name__ == "__main__":
    parts = ['#include "ui_assets.h"', ""]
    total = 0
    for f in FONTS:
        src, n = gen_font(*f)
        parts += [src, ""]
        total += n
        print(f"{f[0]}: {n} bytes")
    open(os.path.join(OUT, "ui_fonts.c"), "w").write("\n".join(parts))
    src, n = gen_icons()
    open(os.path.join(OUT, "ui_icons.c"), "w").write('#include "ui_assets.h"\n\n' + src + "\n\n" + gen_glyphs() + "\n")
    print(f"fonts {total} bytes, icons {n} bytes")
