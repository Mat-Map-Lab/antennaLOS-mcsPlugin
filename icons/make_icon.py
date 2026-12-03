# Builds antenna_los.ico. Only needed to change the icon: the .ico is checked in and
# used as is by build_exe.bat. Needs Pillow and Google Chrome.
#   make_icon.py          writes antenna_los.ico and icon_preview.png
#   make_icon.py compare  writes only icon_preview.png, with every style
import os
import pathlib
import subprocess
import sys
import tempfile

from PIL import Image

OUT = pathlib.Path(__file__).resolve().parent
FULL_SIZES = (256, 128, 64, 48, 40)
SMALL_SIZES = (32, 24, 20, 16)
STYLES = {  # globe light, globe dark, land, mast, signal
    'dark': ('#8fd0ff', '#3f97ea', '#7ccf7f', '#10202f', '#e8380d'),
    'white': ('#3d93e6', '#0f4c9e', '#3c9c55', '#ffffff', '#ffb31a'),
}
STYLE = 'dark'


def land(cx, cy, r, color, count=3):
    # Simplified Americas / Greenland / Africa shapes on a unit globe, clipped by the caller.
    shapes = [
        "M-.78,-.62 L-.45,-.82 L-.05,-.78 L.02,-.55 L-.18,-.42 L-.2,-.22 L-.38,-.12 L-.34,.04 L-.2,.12 L.02,.16 "
        "L.2,.34 L.1,.56 L-.02,.7 L-.1,.95 L-.22,.9 L-.24,.6 L-.4,.36 L-.36,.18 L-.56,0 L-.7,-.28 Z",
        "M.12,-.95 L.36,-.9 L.34,-.66 L.18,-.62 Z",
        "M.66,-.4 L.95,-.45 L1.1,.3 L.86,.5 L.76,.14 L.6,.06 L.56,-.2 Z",
    ]
    return (f'<g transform="translate({cx},{cy}) scale({r})" fill="{color}" stroke="{color}" stroke-width=".05" '
            'stroke-linejoin="round">' + ''.join(f'<path d="{d}"/>' for d in shapes[:count]) + '</g>')


def globe(c0, c1, landc, count):
    # Fills the icon; no outline, so nothing is left to blur at small sizes.
    return ('<defs><radialGradient id="g" cx=".35" cy=".3" r=".8">'
            f'<stop offset="0" stop-color="{c0}"/><stop offset="1" stop-color="{c1}"/></radialGradient>'
            '<clipPath id="gc"><circle cx="130" cy="130" r="124"/></clipPath></defs>'
            '<circle cx="130" cy="130" r="124" fill="url(#g)"/>'
            f'<g clip-path="url(#gc)">{land(188, 130, 124, landc, count)}</g>')


def mast(x, y0, y1, hw, color, w, wx, braces):
    style = f'fill="none" stroke="{color}" stroke-linecap="round" stroke-linejoin="round"'
    o = f'<path d="M{x-hw},{y1} L{x},{y0} L{x+hw},{y1}" stroke-width="{w}" {style}/><path stroke-width="{wx}" {style} d="'
    for a, b in braces:  # one X between heights a and b (fractions of the mast)
        ya, yb = y0 + (y1 - y0) * a, y0 + (y1 - y0) * b
        o += f' M{x-hw*a},{ya} L{x+hw*b},{yb} M{x+hw*a},{ya} L{x-hw*b},{yb}'
    return o + '"/>'


def waves(x, y, color, w, radii):
    o = f'<g fill="none" stroke="{color}" stroke-width="{w}" stroke-linecap="round">'
    for r in radii:
        d, v = r * .77, r * .64
        o += f'<path d="M{x+d},{y-v} A{r},{r} 0 0 1 {x+d},{y+v} M{x-d},{y-v} A{r},{r} 0 0 0 {x-d},{y+v}"/>'
    return o + '</g>'


def svg(body):
    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 256 256">{body}</svg>'


def draw(style, small):
    c0, c1, landc, mastc, sig = STYLES[style]
    if small:
        antenna = (mast(102, 72, 226, 56, mastc, 21, 13, ((.52, 1),)) + f'<circle cx="102" cy="66" r="23" fill="{sig}"/>'
                   + waves(102, 66, sig, 20, (58,)))
    else:
        antenna = (mast(102, 72, 226, 56, mastc, 14, 9, ((.34, .64), (.64, 1))) + f'<circle cx="102" cy="66" r="18" fill="{sig}"/>'
                   + waves(102, 66, sig, 13, (40, 66)))
    return svg(globe(c0, c1, landc, 1 if small else 3) + antenna)


def chrome():
    for base in (os.environ.get('ProgramFiles', ''), os.environ.get('ProgramFiles(x86)', '')):
        exe = pathlib.Path(base) / 'Google/Chrome/Application/chrome.exe'
        if exe.is_file():
            return str(exe)
    raise SystemExit('Google Chrome not found')


def render(text, tmp, name):
    page, png = pathlib.Path(tmp) / f'{name}.html', pathlib.Path(tmp) / f'{name}.png'
    page.write_text('<!DOCTYPE html><meta charset="utf-8"><body style="margin:0">'
                    + text.replace('<svg ', '<svg width="1024" height="1024" style="display:block" ', 1), encoding='utf-8')
    subprocess.run([chrome(), '--headless=new', '--hide-scrollbars', '--window-size=1024,1024', '--force-device-scale-factor=1',
                    '--default-background-color=00000000', f'--user-data-dir={tmp}/profile', f'--screenshot={png}', page.as_uri()],
                   check=True, capture_output=True)
    with Image.open(png) as im:
        return im.convert('RGBA')


def build(style):
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        full, small = render(draw(style, False), tmp, 'full'), render(draw(style, True), tmp, 'small')
    return ([full.resize((n, n), Image.LANCZOS) for n in FULL_SIZES]
            + [small.resize((n, n), Image.LANCZOS) for n in SMALL_SIZES])


def preview(sets):
    # Every size on white, dark and purple backgrounds; small sizes also enlarged.
    sheet = Image.new('RGBA', (1000, 300 * 3 * len(sets)), '#ffffff')
    top = 0
    for images in sets:
        for bg in ('#ffffff', '#1f2329', '#5f3f8c'):
            sheet.paste(bg, (0, top, 1000, top + 300))
            x = 20
            for im in images:
                sheet.alpha_composite(im, (x, top + 20))
                x += im.width + 24
            x = 300
            for im in images[-4:]:
                sheet.alpha_composite(im.resize((im.width * 4, im.height * 4), Image.NEAREST), (x, top + 160))
                x += im.width * 4 + 30
            top += 300
    sheet.convert('RGB').save(OUT / 'icon_preview.png')


if sys.argv[1:] == ['compare']:
    preview([build(s) for s in STYLES])
else:
    icons = build(STYLE)
    icons[0].save(OUT / 'antenna_los.ico', sizes=[im.size for im in icons], append_images=icons[1:])
    preview([icons])
