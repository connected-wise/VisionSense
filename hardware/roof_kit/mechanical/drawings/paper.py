"""One A3 sheet: lines, text, tables, dimensions, title block. Writes the same content as PDF and as SVG. Units: mm on paper, origin at the lower left corner.

Text sizes are font sizes in mm. check() finds text that touches other text, leaves the frame or has a line through it.
"""
import base64
import io
import math
import re
from pathlib import Path

from fontTools import subset
from fontTools.ttLib import TTFont as FT
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from shapely.geometry import LineString, Polygon, box
from shapely.strtree import STRtree

W, H = 420.0, 297.0
FRAME = (20.0, 10.0, W - 10.0, H - 10.0)               # x0, y0, x1, y1
# line widths
THICK, VISIBLE, THIN, HAIR = .5, .32, .16, .11
BLACK, GREY, BLUE, ORANGE, RED = '#111111', '#7a7a7a', '#1f5fa8', '#c2570c', '#b3261e'
# text sizes
T_DIM, T_TAB, T_NOTE, T_VIEW = 3.1, 2.75, 2.85, 3.7

FONT_DIRS = ('/usr/share/fonts/truetype/ibm-plex', '/usr/share/fonts/truetype/liberation', '/usr/share/fonts/truetype/dejavu')
FONTS = (('IBMPlexSans-Regular.ttf', 'IBMPlexSans-SemiBold.ttf', 'IBM Plex Sans'), ('LiberationSans-Regular.ttf', 'LiberationSans-Bold.ttf', 'Liberation Sans'),
         ('DejaVuSans.ttf', 'DejaVuSans-Bold.ttf', 'DejaVu Sans'))


def _find_font():
    for a, b, n in FONTS:
        for d in FONT_DIRS:
            if (Path(d) / a).exists() and (Path(d) / b).exists():
                return Path(d) / a, Path(d) / b, n
    raise FileNotFoundError('no font found, see FONT_DIRS in paper.py')


REG_TTF, BOLD_TTF, FAMILY = _find_font()
pdfmetrics.registerFont(TTFont('R', str(REG_TTF)))
pdfmetrics.registerFont(TTFont('B', str(BOLD_TTF)))
CMAP = {f: set(FT(str(p)).getBestCmap()) for f, p in (('R', REG_TTF), ('B', BOLD_TTF))}
CAP = .70                                              # cap height of the font, share of the size


def width(s, size, bold=False):
    return pdfmetrics.stringWidth(s, 'B' if bold else 'R', size)


def num(v, d=2):
    """Number for a dimension: at most d decimals, no zeros at the end."""
    s = f'{v:.{d}f}'.rstrip('0').rstrip('.') if d else f'{v:.0f}'
    return '0' if s in ('-0', '') else s


def wrap(s, w, size, bold=False):
    if '\n' in s:
        return [q for t in s.split('\n') for q in wrap(t, w, size, bold)]
    out, line = [], ''
    s = re.sub(r'(?<=\d) (?=(%|mm|cm|m|°|K|W|N|Nm|kg|g|l|ml|h)\b|%|°)', '\x01', s)      # a number and its unit stay on one line
    for word in s.split(' '):
        t = (line + ' ' + word).strip()
        if width(t.replace('\x01', ' '), size, bold) > w and line:
            out.append(line)
            line = word
        else:
            line = t
    return [q.replace('\x01', ' ') for q in out + [line]]


class Sheet:
    def __init__(self, number, title, page, pages, scale='', parts='', name=''):
        self.number, self.title, self.page, self.pages, self.scale, self.parts = number, title, page, pages, scale, parts
        self.name = name                               # file name
        self.paths, self.texts, self.top = [], [], []  # top: paths above the masks of the text
        self.warn = []

    # ---------------------------------------------------------------- basic shapes
    def line(self, pts, w=THIN, color=BLACK, dash=None, close=False, fill=None, top=False, tag=''):
        (self.top if top else self.paths).append(dict(rings=[[(float(x), float(y)) for x, y in pts]], w=w, color=color, dash=dash, close=close, fill=fill, tag=tag))

    def area(self, poly, fill, w=0, color=BLACK, alpha=1.0, tag='area'):
        """shapely polygon with holes."""
        for p in (poly.geoms if hasattr(poly, 'geoms') else [poly]):
            if p.is_empty or p.geom_type != 'Polygon':
                continue
            self.paths.append(dict(rings=[list(p.exterior.coords)] + [list(h.coords) for h in p.interiors], w=w, color=color, dash=None, close=True, fill=fill, tag=tag, alpha=alpha))

    def rect(self, x0, y0, x1, y1, w=THIN, fill=None, color=BLACK, top=False, tag=''):
        self.line([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], w, color, None, True, fill, top, tag)

    def circle(self, x, y, r, w=THIN, color=BLACK, dash=None, fill=None, top=False, tag=''):
        n = max(24, int(r * 8))
        self.line([(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n)) for i in range(n)], w, color, dash, True, fill, top, tag)

    def text(self, x, y, s, size=T_NOTE, anchor='l', bold=False, rot=0, color=BLACK, mask=False, free=False, pad=.25, over=()):
        """y is the base line. anchor l, c, r. mask: white field behind the text. free: skip the check for lines through the text.
        pad: margin of the white field. over: kinds of lines that the white field may cover without a finding."""
        s = str(s)
        if not s:
            return
        miss = {c for c in s if ord(c) not in CMAP['B' if bold else 'R']}
        if miss:
            raise ValueError(f'the font has no {miss} for "{s}"')
        self.texts.append(dict(x=float(x), y=float(y), s=s, size=size, anchor=anchor, bold=bold, rot=rot, color=color, mask=mask, free=free, pad=pad, over=over))

    @staticmethod
    def bbox(t, pad=0.0):
        w = width(t['s'], t['size'], t['bold'])
        x0 = {'l': 0, 'c': -w / 2, 'r': -w}[t['anchor']]
        y0, y1 = -.18 * t['size'], .76 * t['size']
        a = math.radians(t['rot'])
        c, s = math.cos(a), math.sin(a)
        return Polygon([(t['x'] + x * c - y * s, t['y'] + x * s + y * c) for x, y in ((x0 - pad, y0 - pad), (x0 + w + pad, y0 - pad), (x0 + w + pad, y1 + pad), (x0 - pad, y1 + pad))])

    # ---------------------------------------------------------------- arrows, leaders, flags
    def arrow(self, x, y, dx, dy, color=BLACK, size=2.3, half=.38):
        """Arrow head with its tip at x, y, pointing along dx, dy."""
        n = math.hypot(dx, dy)
        ux, uy = dx / n, dy / n
        self.line([(x, y), (x - ux * size - uy * half, y - uy * size + ux * half), (x - ux * size + uy * half, y - uy * size - ux * half)], 0, color, None, True, color, tag='dim')

    def dot(self, x, y, r=.55, color=BLACK):
        self.circle(x, y, r, 0, color, fill=color, tag='dim')

    def leader(self, tip, at, s, size=T_DIM, head='arrow', color=BLACK, anchor=None, bold=False, extra=()):
        """Text with a line to a point. at: start of the shelf below the text. Several lines of text are possible."""
        lines = [s] if isinstance(s, str) else list(s)
        (tx, ty), (x, y) = tip, at
        w = max(width(q, size, bold) for q in lines)
        right = (x >= tx) if anchor is None else anchor == 'l'
        x1 = x + (w + 1.5 if right else -w - 1.5)
        n = len(lines)
        field = box(min(x, x1) + .6, y + .3, max(x, x1) - .6, y + .9 + (n - .15) * size * 1.25)      # the text stands here
        free = [c for c in ((x, y), (x1, y)) if not LineString([tip, c]).intersects(field)]
        up = bool(free)                                # else the text hangs below the shelf
        j = min(free, key=lambda c: math.dist(c, tip)) if free and (x, y) not in free else (x, y)
        self.line([(x, y), (x1, y)], THIN, color, tag='lead')
        for q in (tip, *extra):
            self.line([q, j], THIN, color, tag='lead')
            if head == 'arrow':
                self.arrow(*q, q[0] - j[0], q[1] - j[1], color)
            elif head == 'dot':
                self.dot(*q, color=color)
        for i, q in enumerate(lines):
            self.text(x + (.9 if right else -.9), y + (.9 + (n - 1 - i) * size * 1.25 if up else -(i + .85) * size * 1.25 + .2), q, size, 'l' if right else 'r', bold, color=color, mask=True, pad=.15, over=('ext', 'centre', 'hatch', 'lead'))

    def balloon(self, n, at, tip=None, r=3.6, color=BLACK, size=3.1, head='dot'):
        """Item number in a circle with a line to the part."""
        x, y = at
        if tip is not None:
            d = math.hypot(tip[0] - x, tip[1] - y)
            self.line([(x + (tip[0] - x) / d * r, y + (tip[1] - y) / d * r), tip], THIN, color, tag='lead', top=True)
            if head == 'dot':
                self.circle(*tip, .55, 0, color, fill=color, tag='dim', top=True)
        self.circle(x, y, r, .22, color, fill='#ffffff', tag='balloon', top=True)
        self.text(x, y - size * CAP / 2, n, size, 'c', True, color=color, free=True)

    def flag(self, s, x, y, color=RED, size=2.7):
        """Mark of a tight tolerance, points to a row of the tolerance table."""
        w, h = max(6.2, width(s, size, True) + 2.6), 2.1
        self.line([(x - w / 2, y), (x - w / 2 + 1.3, y + h), (x + w / 2 - 1.3, y + h), (x + w / 2, y), (x + w / 2 - 1.3, y - h), (x - w / 2 + 1.3, y - h)], .2, color, close=True, fill='#ffffff', top=True, tag='balloon')
        self.text(x, y - size * CAP / 2, s, size, 'c', True, color=color, free=True)

    def flag_at(self, s, at, tip, color=RED):
        d = math.hypot(tip[0] - at[0], tip[1] - at[1])
        if d > 3:
            self.line([at, tip], THIN, color, tag='lead')
            self.arrow(*tip, tip[0] - at[0], tip[1] - at[1], color)
        self.flag(s, *at, color)

    # ---------------------------------------------------------------- dimensions on paper points
    def dim(self, a, b, pos, s, axis='h', size=T_DIM, shift=0.0, color=BLACK, gap=.8, out=None):
        """Linear dimension between the paper points a and b. axis h: line at y = pos, v: line at x = pos. shift moves the text along the line."""
        i = 0 if axis == 'h' else 1
        if a[i] > b[i]:
            a, b = b, a
        k = lambda u, v: (u, v) if axis == 'h' else (v, u)
        for q in (a, b):                               # extension lines
            d = pos - q[1 - i]
            if abs(d) > 1.0:
                e = math.copysign(1, d)
                self.line([k(q[i], q[1 - i] + e * gap), k(q[i], pos + e * 1.2)], HAIR, color, tag='ext')
        ln, w = b[i] - a[i], width(s, size)
        inside = ln > 6.5
        fits = ln > w + (.6 if inside and out is None else 6.0 if ln < 14 else 1.0)
        if inside:
            self.line([k(a[i], pos), k(b[i], pos)], THIN, color, tag='dim')
            self.arrow(*k(a[i], pos), *k(-1, 0), color)
            self.arrow(*k(b[i], pos), *k(1, 0), color)
        else:
            self.line([k(a[i] - 5, pos), k(b[i] + 5, pos)], THIN, color, tag='dim')
            self.arrow(*k(a[i], pos), *k(1, 0), color)
            self.arrow(*k(b[i], pos), *k(-1, 0), color)
        t = (a[i] + b[i]) / 2 + shift
        if (not fits or w > ln - .5) and not shift:
            side = out if out is not None else 1
            t = b[i] + (5.5 if not inside else 1.5) + w / 2 if side > 0 else a[i] - (5.5 if not inside else 1.5) - w / 2
            self.line([k(b[i] if side > 0 else a[i], pos), k(t + side * w / 2, pos)], THIN, color, tag='dim')
        elif shift and (t + w / 2 > b[i] or t - w / 2 < a[i]):
            self.line([k(b[i] if shift > 0 else a[i], pos), k(t + math.copysign(w / 2, shift), pos)], THIN, color, tag='dim')
        x, y = (t, pos + .8) if axis == 'h' else (pos - .8, t)
        self.text(x, y, s, size, 'c', rot=0 if axis == 'h' else 90, color=color, mask=True, pad=.1, over=('ext', 'centre', 'lead', 'hatch'))

    # ---------------------------------------------------------------- tables and notes
    def table(self, x, y, cols, rows, size=T_TAB, head=True, row_h=None, bold_first=False, draw=None):
        """Table with its upper left corner at x, y. cols: (title, width, anchor). Cells wrap. Returns the lower edge.
        draw: function(sheet, row, col, x, y, w, h) that may draw a cell itself and then returns True."""
        rh = row_h or size * 1.42
        y0 = y
        table = ([[c[0] for c in cols]] if head else []) + [list(r) for r in rows]
        for i, r in enumerate(table):
            b = head and i == 0
            cell = [wrap(str(v), c[1] - 1.8, size, b or (bold_first and j == 0)) if v != '' else [] for j, (v, c) in enumerate(zip(r, cols))]
            n = max(1, max(len(c) for c in cell))
            h = n * size * 1.22 + (rh - size * 1.22)
            if b:
                self.rect(x, y - h, x + sum(c[1] for c in cols), y, 0, '#e9ecef', tag='area')
            if i == 0:
                self._hline(x, y, cols, .3)
            cx = x
            for j, (c, lines) in enumerate(zip(cols, cell)):
                if not (draw and not b and draw(self, i - (1 if head else 0), j, cx, y - h, c[1], h)):
                    a = c[2] if len(c) > 2 else 'l'
                    for m, q in enumerate(lines):
                        self.text(cx + {'l': .9, 'c': c[1] / 2, 'r': c[1] - .9}[a], y - size * .98 - m * size * 1.22 - (rh - size * 1.22) / 2 + size * .08, q, size, a, b or (bold_first and j == 0))
                cx += c[1]
            y -= h
            self._hline(x, y, cols, .3 if b or i == len(table) - 1 else HAIR)
        cx = x
        for c in [(0, 0)] + list(cols):
            cx += c[1]
            self.line([(cx, y0), (cx, y)], .3 if cx in (x, x + sum(q[1] for q in cols)) else HAIR, tag='table')
        return y

    def _hline(self, x, y, cols, w):
        self.line([(x, y), (x + sum(c[1] for c in cols), y)], w, tag='table')

    def notes(self, x, y, w, lines, title='Notes', size=T_NOTE, numbered=True):
        if title:
            self.text(x, y - size, title, size + .5, bold=True)
            y -= size * 1.75
        k = 0
        for s in lines:
            k += 1
            ind = 5.0 if numbered else 0
            if numbered:
                self.text(x, y - size, f'{k}', size)
            for q in wrap(s, w - ind, size):
                self.text(x + ind, y - size, q, size)
                y -= size * 1.3
            y -= size * .3
        return y

    def view_label(self, x, y, s, sub='', anchor='c'):
        self.text(x, y, s, T_VIEW, anchor, True)
        if sub:
            self.text(x, y - 4.2, sub, T_NOTE, anchor)

    # ---------------------------------------------------------------- frame and title block
    TB = (185.0, 42.0)

    def frame(self, meta):
        x0, y0, x1, y1 = FRAME
        self.rect(x0, y0, x1, y1, .6, tag='frame')
        for i in range(1, 8):                          # zones
            x = x0 + (x1 - x0) * i / 8
            for a, b in ((y0 - 3.5, y0), (y1, y1 + 3.5)):
                self.line([(x, a), (x, b)], THIN, tag='frame')
        for i in range(8):
            x = x0 + (x1 - x0) * (i + .5) / 8
            self.text(x, y0 - 3.6, str(i + 1), 2.6, 'c', color=GREY)
            self.text(x, y1 + 1.3, str(i + 1), 2.6, 'c', color=GREY)
        for i in range(1, 6):
            y = y0 + (y1 - y0) * i / 6
            for a, b in ((x0 - 3.5, x0), (x1, x1 + 3.5)):
                self.line([(a, y), (b, y)], THIN, tag='frame')
        for i in range(6):
            y = y0 + (y1 - y0) * (i + .5) / 6
            for x in (x0 - 2.4, x1 + 2.4):
                self.text(x, y - 1, 'FEDCBA'[i], 2.6, 'c', color=GREY)
        w, h = self.TB
        X, Y = x1 - w, y0
        self.rect(X, Y, x1, Y + h, .5, '#ffffff', tag='frame')
        ln = lambda *p: self.line(p, .22, tag='frame')
        rows = [Y + 31, Y + 20.5, Y + 10]
        for y in rows:
            ln((X, y), (x1, y))

        def cell(x, y, cap, val, size=3.2, bold=False, color=BLACK):
            self.text(x + 1.2, y - 2.9, cap, 2.2, color=GREY)
            self.text(x + 1.2, y - 7.6, val, size, bold=bold, color=color)
        self.text(X + 1.2, Y + h - 2.9, 'Project', 2.2, color=GREY)
        self.text(X + 1.2, Y + h - 8.2, meta['project'], 3.6, bold=True)
        self.text(X + 56.2, Y + h - 2.9, 'Title', 2.2, color=GREY)
        self.text(X + 56.2, Y + h - 8.2, self.title, 4.3, bold=True)
        ln((X + 55, Y + h), (X + 55, rows[0]))
        c = [0, 55, 84, 105, 122, 152, w]
        for q in c[1:-1]:
            ln((X + q, rows[0]), (X + q, rows[1]))
        for q, cap, v, b in ((0, 'Drawing number', self.number, True), (55, 'Sheet', f'{self.page} of {self.pages}', False), (84, 'Revision', meta['rev'], False), (105, 'Size', 'A3', False), (122, 'Date', meta['date'], False), (152, 'Main scale', self.scale, False)):
            cell(X + q, rows[0], cap, v, bold=b)
        for q in (55, 122):
            ln((X + q, rows[1]), (X + q, rows[2]))
        cell(X, rows[1], 'Status', 'NOT RELEASED, NOT BUILT', 3.4, True, RED)
        cell(X + 55, rows[1], 'General tolerances', 'ISO 2768-mK, dimensions in mm', 3.0)
        cell(X + 122, rows[1], 'Edges', 'broken 0.2 to 0.5, no burrs', 3.0)
        ln((X + 122, rows[2]), (X + 122, Y))
        cell(X, rows[2], 'Part numbers', self.parts or 'see part list on this sheet', 3.0)
        cell(X + 122, rows[2], 'Made by', f'drawings.py, model {meta["state"]}', 3.0)

    # ---------------------------------------------------------------- check
    def check(self):
        out = []
        b = [self.bbox(t) for t in self.texts]
        tree = STRtree(b)
        for i, p in enumerate(b):
            for j in tree.query(p):
                if j > i and p.intersection(b[j]).area > .12:
                    out.append(f'text on text: "{self.texts[i]["s"][:40]}" / "{self.texts[j]["s"][:40]}"')
            x0, y0, x1, y1 = p.bounds
            if x0 < 11 or y0 < 5 or x1 > W - 5 or y1 > H - 4:
                out.append(f'outside: "{self.texts[i]["s"][:50]}"')
        small = [q.buffer(-.18) for q in b]
        lines = [(LineString(r + ([r[0]] if q['close'] else [])), q['tag']) for q in self.paths + self.top if q['w'] > 0 or q['tag'] == 'dim' for r in q['rings'] if len(r) > 1]
        lt = STRtree([a for a, _ in lines])
        out += [f'table past the frame at {a.bounds}' for a, g in lines if g == 'table' and (a.bounds[0] < 20 or a.bounds[2] > W - 10 or a.bounds[1] < 10 or a.bounds[3] > H - 10)]
        for t, p in zip(self.texts, small):
            if t['free'] or (t['mask'] and not t['over']):
                continue
            hit = {lines[j][1] for j in lt.query(p) if lines[j][0].intersects(p)} - set(t['over'])
            if hit:
                out.append(f'line through text: "{t["s"][:50]}" ({", ".join(sorted(h or "?" for h in hit))}) at {t["x"]:.0f},{t["y"]:.0f}')
        return out + self.warn

    # ---------------------------------------------------------------- output
    def pdf(self, c):
        """Draws the sheet on a page of a reportlab canvas."""
        def path(q):
            p = c.beginPath()
            for r in q['rings']:
                p.moveTo(r[0][0] * mm, r[0][1] * mm)
                for x, y in r[1:]:
                    p.lineTo(x * mm, y * mm)
                if q['close']:
                    p.close()
            if q['w']:
                c.setLineWidth(q['w'] * mm)
                c.setStrokeColor(q['color'])
                c.setDash(*([[v * mm for v in q['dash']], 0] if q['dash'] else [[], 0]))
            if q['fill']:
                c.setFillColor(q['fill'])
            c.setFillAlpha(q.get('alpha', 1.0))
            c.drawPath(p, stroke=1 if q['w'] else 0, fill=1 if q['fill'] else 0, fillMode=0)
            c.setFillAlpha(1.0)
        c.setPageSize((W * mm, H * mm))
        c.setLineCap(1)
        c.setLineJoin(1)
        for q in self.paths:
            path(q)
        for t in self.texts:
            if t['mask']:
                path(dict(rings=[list(self.bbox(t, t['pad']).exterior.coords)], w=0, fill='#ffffff', close=True))
        for q in self.top:
            path(q)
        for t in self.texts:
            c.saveState()
            c.translate(t['x'] * mm, t['y'] * mm)
            c.rotate(t['rot'])
            c.setFillColor(t['color'])
            c.setFont('B' if t['bold'] else 'R', t['size'] * mm)
            {'l': c.drawString, 'c': c.drawCentredString, 'r': c.drawRightString}[t['anchor']](0, 0, t['s'])
            c.restoreState()
        c.showPage()

    def svg(self):
        esc = lambda s: s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        n = lambda v: f'{v:.2f}'.rstrip('0').rstrip('.')
        out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:g}mm" height="{H:g}mm" viewBox="0 0 {W:g} {H:g}">', f'<title>{esc(self.number)} {self.page}/{self.pages} {esc(self.title)}</title>', '<style>']
        for f, p, wt in (('R', REG_TTF, 400), ('B', BOLD_TTF, 600)):
            used = {c for t in self.texts if t['bold'] == (f == 'B') for c in t['s']}
            if used:
                out.append(f'@font-face{{font-family:"Sheet";font-weight:{wt};src:url(data:font/woff;base64,{_subset(p, frozenset(used))}) format("woff")}}')
        out.append(f'text{{font-family:"Sheet","{FAMILY}",Arial,sans-serif}}.b{{font-weight:600}}</style><rect width="{W:g}" height="{H:g}" fill="#fff"/>')
        out.append('<g fill="none" stroke-linecap="round" stroke-linejoin="round">')

        def path(q):
            d = ''
            for r in q['rings']:
                px, py = round(r[0][0], 2), round(H - r[0][1], 2)
                d += f'M{n(px)} {n(py)}'
                for x, y in r[1:]:
                    x, y = round(x, 2), round(H - y, 2)
                    d += f'l{n(x - px)} {n(y - py)}'
                    px, py = x, y
                d += 'z' if q['close'] else ''
            a = f' stroke="{q["color"]}" stroke-width="{n(q["w"])}"' if q['w'] else ''
            a += f' stroke-dasharray="{" ".join(map(n, q["dash"]))}"' if q.get('dash') else ''
            a += f' fill="{q["fill"]}" fill-rule="evenodd"' if q['fill'] else ''
            a += f' fill-opacity="{q["alpha"]:g}"' if q.get('alpha', 1.0) != 1.0 else ''
            out.append(f'<path d="{d}"{a}/>')
        last = None
        for q in self.paths:                           # one path element for neighbours with the same style
            key = (q['w'], q['color'], tuple(q['dash'] or ()), q['close'], q['fill'], q.get('alpha', 1.0))
            if last and last[0] == key and not q['fill']:
                last[1]['rings'] = last[1]['rings'] + q['rings']
                continue
            if last:
                path(last[1])
            last = (key, dict(q))
        if last:
            path(last[1])
        for t in self.texts:
            if t['mask']:
                path(dict(rings=[list(self.bbox(t, t['pad']).exterior.coords)], w=0, fill='#ffffff', close=True))
        for q in self.top:
            path(q)
        out.append('</g>')
        for t in self.texts:
            x, y = n(t['x']), n(H - t['y'])
            a = f' transform="rotate({-t["rot"]:g} {x} {y})"' if t['rot'] else ''
            a += {'l': '', 'c': ' text-anchor="middle"', 'r': ' text-anchor="end"'}[t['anchor']] + (' class="b"' if t['bold'] else '')
            out.append(f'<text x="{x}" y="{y}" font-size="{t["size"]:g}" fill="{t["color"]}"{a}>{esc(t["s"])}</text>')
        return '\n'.join(out) + '\n</svg>\n'


_SUB = {}


def _subset(path, chars):
    if (path, chars) not in _SUB:
        o = subset.Options()
        o.flavor, o.layout_features, o.hinting, o.notdef_outline = 'woff', ['kern'], False, True
        o.drop_tables += ['meta']
        f = subset.load_font(str(path), o)
        s = subset.Subsetter(o)
        s.populate(unicodes=[ord(c) for c in chars])
        s.subset(f)
        f['head'].modified = f['head'].created         # same bytes in every run
        b = io.BytesIO()
        f.recalcTimestamp = False
        f.flavor = 'woff'
        f.save(b)
        _SUB[path, chars] = base64.b64encode(b.getvalue()).decode()
    return _SUB[path, chars]


def book(sheets, path, title):
    c = canvas.Canvas(str(path), pageCompression=1, invariant=1, initialFontName='R')
    c.setTitle(title)
    c.setAuthor('VisionSense RK1')
    c.setSubject('Not released, not built')
    for s in sheets:
        c.bookmarkPage(f'{s.name}')
        c.addOutlineEntry(f'{s.number} sheet {s.page}: {s.title}', s.name, 0)
        s.pdf(c)
    c.save()
