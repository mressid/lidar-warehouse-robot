#!/usr/bin/env python3
"""Build presentation.pptx, the PowerPoint version of presentation.html.

Needs python-pptx and Pillow. Same 1280x720 grid as the HTML (1 px = 9525 EMU).
"""
import copy
import io
import json
import math
import pathlib
import uuid

from lxml import etree
from PIL import Image, ImageDraw, ImageFont
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.dml import MSO_LINE_DASH_STYLE, MSO_THEME_COLOR
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE, PP_PLACEHOLDER
from pptx.enum.text import MSO_ANCHOR, MSO_AUTO_SIZE, PP_ALIGN
from pptx.opc.constants import RELATIONSHIP_TYPE as RT
from pptx.oxml.ns import qn
from pptx.util import Emu, Pt

ROOT = pathlib.Path(__file__).resolve().parent
MEDIA = ROOT / 'media'
DATA = json.loads((ROOT / 'data.json').read_text())
with Image.open(MEDIA / 'exploration.png') as _im:
    EXPLO_RATIO = _im.height / _im.width

# ------------------------------------------------------------------ theme
PALETTE = {'dk1': '0B1220', 'lt1': 'EEF4FF', 'dk2': '131E33', 'lt2': '93A6C6',
           'accent1': '4FD1FF', 'accent2': 'F8843F', 'accent3': '22D3A5', 'accent4': 'F6C344',
           'accent5': '2B86D9', 'accent6': 'FF6B6B', 'hlink': '4FD1FF', 'folHlink': '93A6C6'}
BG, INK, PANEL, MUTED = (MSO_THEME_COLOR.DARK_1, MSO_THEME_COLOR.LIGHT_1,
                         MSO_THEME_COLOR.DARK_2, MSO_THEME_COLOR.LIGHT_2)
CYAN, ORANGE, GREEN = MSO_THEME_COLOR.ACCENT_1, MSO_THEME_COLOR.ACCENT_2, MSO_THEME_COLOR.ACCENT_3
YELLOW, BLUE, RED = MSO_THEME_COLOR.ACCENT_4, MSO_THEME_COLOR.ACCENT_5, MSO_THEME_COLOR.ACCENT_6
LINE, DIM = '243352', '5D7095'
SECTIONS = ['Contexte', 'Objectifs', 'Technologies', 'Conception', 'Réalisation', 'Résultats']
MONO = 'Courier New'


def E(px):
    return Emu(int(round(px * 9525)))


def paint(color_format, color):
    if isinstance(color, str):
        color_format.rgb = RGBColor.from_string(color)
    else:
        color_format.theme_color = color


# ------------------------------------------------------------------ drawing
def box(tree, x, y, w, h, fill=PANEL, line=LINE, width=1, radius=16, shape=None, name=None):
    kind = shape if shape is not None else (MSO_SHAPE.ROUNDED_RECTANGLE if radius else MSO_SHAPE.RECTANGLE)
    s = tree.add_shape(kind, E(x), E(y), E(w), E(h))
    if kind == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = min(0.5, radius / min(w, h))
    if fill is None:
        s.fill.background()
    else:
        s.fill.solid()
        paint(s.fill.fore_color, fill)
    if line is None:
        s.line.fill.background()
    else:
        paint(s.line.color, line)
        s.line.width = E(width)
    style = s._element.find(qn('p:style'))      # drop the default shadow and theme style
    if style is not None:
        s._element.remove(style)
    if name:
        s.name = name
    return s


def fill_text(frame, content, size, color=INK, bold=False, align='l', anchor='t',
              font=None, spacing=1.0, after=0, char_spacing=0):
    """content: a string, or a list of paragraphs; a paragraph is a string or a list of (text, {options})."""
    frame.word_wrap = True
    frame.auto_size = MSO_AUTO_SIZE.NONE
    for side in ('margin_left', 'margin_right', 'margin_top', 'margin_bottom'):
        setattr(frame, side, 0)
    frame.vertical_anchor = {'t': MSO_ANCHOR.TOP, 'm': MSO_ANCHOR.MIDDLE, 'b': MSO_ANCHOR.BOTTOM}[anchor]
    paragraphs = content.split('\n') if isinstance(content, str) else content
    for i, para in enumerate(paragraphs):
        p = frame.paragraphs[0] if i == 0 else frame.add_paragraph()
        p.alignment = {'l': PP_ALIGN.LEFT, 'c': PP_ALIGN.CENTER, 'r': PP_ALIGN.RIGHT}[align]
        p.line_spacing = spacing
        p.space_after = Pt(after * 0.75)
        for text, opt in ([(para, {})] if isinstance(para, str) else para):
            r = p.add_run()
            r.text = text
            f = r.font
            f.size = Pt(round(opt.get('size', size) * 0.77 * 2) / 2)
            f.bold = opt.get('bold', bold)
            paint(f.color, opt.get('color', color))
            if opt.get('font', font):
                f.name = opt.get('font', font)
            if opt.get('sub'):
                r._r.get_or_add_rPr().set('baseline', '-25000')
            if char_spacing:
                r._r.get_or_add_rPr().set('spc', str(int(char_spacing * 75)))


def text(tree, x, y, w, h, content, size, **kw):
    t = tree.add_textbox(E(x), E(y), E(w), E(h))
    fill_text(t.text_frame, content, size, **kw)
    return t


def line(tree, x1, y1, x2, y2, color, width=3, dash=False, head=False, tail=False):
    c = tree.add_connector(MSO_CONNECTOR.STRAIGHT, E(x1), E(y1), E(x2), E(y2))
    paint(c.line.color, color)
    c.line.width = E(width)
    if dash:
        c.line.dash_style = MSO_LINE_DASH_STYLE.DASH
    ln = c.line._get_or_add_ln()
    for tag, on in (('a:headEnd', head), ('a:tailEnd', tail)):
        if on:
            end = etree.SubElement(ln, qn(tag))
            end.set('type', 'triangle')
    style = c._element.find(qn('p:style'))
    if style is not None:
        c._element.remove(style)
    return c


def picture(tree, path, x, y, w, h, rounded=14, alt=''):
    p = tree.add_picture(str(path) if isinstance(path, pathlib.Path) else path, E(x), E(y), E(w), E(h))
    if rounded:
        geom = p._element.spPr.find(qn('a:prstGeom'))
        geom.set('prst', 'roundRect')
        av = geom.find(qn('a:avLst'))
        if av is None:
            av = etree.SubElement(geom, qn('a:avLst'))
        gd = etree.SubElement(av, qn('a:gd'))
        gd.set('name', 'adj')
        gd.set('fmla', f'val {int(rounded / min(w, h) * 100000)}')
    p._element.nvPicPr.cNvPr.set('descr', alt)
    return p


# ------------------------------------------------------------------ slides
class Slide:
    def __init__(self, deck, layout, transition, section):
        self.s = deck.slides.add_slide(deck.slide_layouts[layout])
        self.shapes = self.s.shapes
        self.transition, self.section = transition, section
        self.auto, self.clicks, self.loops = [], [], []
        for ph in list(self.s.placeholders):          # keep only the title
            if ph.placeholder_format.idx != 0:
                ph._element.getparent().remove(ph._element)

    def group(self):
        return self.shapes.add_group_shape()

    def on_entry(self, shape, effect='up', delay=0.0, dur=0.6):
        self.auto.append((shape, effect, int(delay * 1000), int(dur * 1000)))
        return shape

    def click(self, *items):
        """Each item is a shape or (shape, effect[, delay])."""
        step = []
        for it in items:
            shape, effect, delay = (it + (0,))[:3] if isinstance(it, tuple) else (it, 'up', 0)
            step.append((shape, effect, int(delay * 1000), 550))
        self.clicks.append(step)

    def title(self, content, x, y, w, h, size, align='l', anchor='t', color=INK):
        t = self.shapes.title
        t.left, t.top, t.width, t.height = E(x), E(y), E(w), E(h)
        t.text_frame.text = ''
        fill_text(t.text_frame, content, size, color=color, bold=True, align=align, anchor=anchor, spacing=0.95)
        for r in t._element.iter(qn('a:rPr')):
            r.set('cap', 'none')
        self.shapes._spTree.append(t._element)
        return t

    def header(self, kicker, title):
        self.on_entry(text(self.shapes, 72, 32, 600, 20, kicker.upper(), 14, color=CYAN, bold=True, char_spacing=3), 'fade')
        self.on_entry(self.title(title, 70, 56, 1140, 54, 44, anchor='m'), 'up', 0.05)
        self.on_entry(box(self.shapes, 72, 116, 84, 5, fill=CYAN, line=None, radius=3), 'wipe', 0.2)

    def footer(self, number, total):
        x = 72
        for k, name in enumerate(SECTIONS):
            w = 24 + len(name) * 7.4
            current = k + 1 == self.section
            if current:
                box(self.shapes, x, 676, w, 24, radius=12)
            text(self.shapes, x, 676, w, 24, name, 13, color=INK if current else DIM, align='c', anchor='m')
            x += w + 8
        n = text(self.shapes, 1090, 676, 118, 24, f'{number} / {total}', 13, color=MUTED, bold=True, align='r', anchor='m')
        # make the page number a real field
        p = n.text_frame.paragraphs[0]
        first = p.runs[0]._r
        first.find(qn('a:t')).text = str(number)
        rpr = first.find(qn('a:rPr'))
        fld = etree.Element(qn('a:fld'), id='{B6F15528-21DE-4FAA-801E-634DDDAF4B2B}', type='slidenum')
        fld.append(copy.deepcopy(rpr))
        etree.SubElement(fld, qn('a:t')).text = str(number)
        first.addprevious(fld)
        first.find(qn('a:t')).text = f' / {total}'


def card(s, x, y, w, h, title=None, body=None, border=LINE, title_color=INK, title_size=20,
         body_size=16.5, badge=None, pad=22):
    g = s.group()
    box(g.shapes, x, y, w, h, line=border, width=1.5 if border != LINE else 1)
    top = y + 18
    if badge is not None:
        num(g.shapes, x + pad, top + 2, badge)
        top += 62
    if title:
        text(g.shapes, x + pad, top, w - 2 * pad, title_size * 1.3, title, title_size, bold=True, color=title_color)
        top += title_size * 1.3 + 8
    if body:
        text(g.shapes, x + pad, top, w - 2 * pad, y + h - top - 8, body, body_size, color=MUTED, spacing=1.05)
    return g


def num(tree, x, y, value, size=42):
    b = box(tree, x, y, size, size, fill=CYAN, line=None, radius=12)
    fill_text(b.text_frame, str(value), 19, color=BG, bold=True, align='c', anchor='m')
    return b


# ------------------------------------------------------------------ timing XML
NS = 'xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main" ' \
     'xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"'
PRESET = {'fade': (10, 0), 'up': (42, 0), 'left': (42, 0), 'right': (42, 0),
          'zoom': (53, 16), 'wipe': (22, 8), 'wipeup': (22, 4), 'wheel': (21, 1), 'hide': (10, 0)}


class Ids:
    def __init__(self):
        self.n = 2

    def __call__(self):
        self.n += 1
        return self.n


def target(spid, para=None):
    inner = f'<p:txEl><p:pRg st="{para}" end="{para}"/></p:txEl>' if para is not None else ''
    return f'<p:tgtEl><p:spTgt spid="{spid}">{inner}</p:spTgt></p:tgtEl>'


def effect_xml(ids, spid, effect, delay, dur, node_type, para=None):
    preset, sub = PRESET[effect]
    cls = 'exit' if effect == 'hide' else 'entr'
    tgt = target(spid, para)

    def behaviour(extra=''):
        return f'<p:cBhvr{extra}><p:cTn id="{ids()}" dur="{dur}" fill="hold"/>{tgt}</p:cBhvr>'

    def set_visibility(value, at=0):
        return (f'<p:set><p:cBhvr><p:cTn id="{ids()}" dur="1" fill="hold"><p:stCondLst><p:cond delay="{at}"/></p:stCondLst></p:cTn>'
                f'{tgt}<p:attrNameLst><p:attrName>style.visibility</p:attrName></p:attrNameLst></p:cBhvr>'
                f'<p:to><p:strVal val="{value}"/></p:to></p:set>')

    def fade(filter_name='fade', way='in'):
        return f'<p:animEffect transition="{way}" filter="{filter_name}">{behaviour()}</p:animEffect>'

    def move(attr, start, end):
        return (f'<p:anim calcmode="lin" valueType="num"><p:cBhvr additive="base"><p:cTn id="{ids()}" dur="{dur}" decel="80000" fill="hold"/>'
                f'{tgt}<p:attrNameLst><p:attrName>{attr}</p:attrName></p:attrNameLst></p:cBhvr><p:tavLst>'
                f'<p:tav tm="0"><p:val><p:strVal val="{start}"/></p:val></p:tav>'
                f'<p:tav tm="100000"><p:val><p:strVal val="{end}"/></p:val></p:tav></p:tavLst></p:anim>')

    head = (f'<p:par><p:cTn id="{ids()}" presetID="{preset}" presetClass="{cls}" presetSubtype="{sub}" fill="hold" '
            f'grpId="0" nodeType="{node_type}"><p:stCondLst><p:cond delay="{delay}"/></p:stCondLst><p:childTnLst>')
    if effect == 'hide':
        body = fade(way='out') + set_visibility('hidden', dur - 1)
    else:
        body = set_visibility('visible')
        if effect in ('up', 'left', 'right'):
            dx = {'up': 0, 'left': -0.05, 'right': 0.05}[effect]
            dy = 0.05 if effect == 'up' else 0
            body += fade() + move('ppt_x', f'#ppt_x+({dx})', '#ppt_x') + move('ppt_y', f'#ppt_y+({dy})', '#ppt_y')
        elif effect == 'zoom':
            body += move('ppt_w', '#ppt_w*0.6', '#ppt_w') + move('ppt_h', '#ppt_h*0.6', '#ppt_h') + fade()
        elif effect == 'wipe':
            body += fade('wipe(left)')
        elif effect == 'wipeup':
            body += fade('wipe(down)')
        elif effect == 'wheel':
            body += fade('wheel(1)')
        else:
            body += fade()
    return head + body + '</p:childTnLst></p:cTn></p:par>'


def loop_xml(ids, spid, kind, path, dur):
    """An endless motion (back and forth) or an endless pulse."""
    if kind == 'move':
        inner = (f'<p:animMotion origin="layout" path="{path}" pathEditMode="relative" ptsTypes="">'
                 f'<p:cBhvr><p:cTn id="{ids()}" dur="{dur}" fill="hold"/>{target(spid)}'
                 '<p:attrNameLst><p:attrName>ppt_x</p:attrName><p:attrName>ppt_y</p:attrName></p:attrNameLst></p:cBhvr></p:animMotion>')
        preset = 'presetID="42" presetClass="path" presetSubtype="0"'
    else:
        inner = (f'<p:animScale><p:cBhvr><p:cTn id="{ids()}" dur="{dur}" fill="hold"/>'
                 f'{target(spid)}</p:cBhvr><p:by x="125000" y="125000"/></p:animScale>')
        preset = 'presetID="6" presetClass="emph" presetSubtype="0"'
    return (f'<p:par><p:cTn id="{ids()}" {preset} repeatCount="indefinite" autoRev="1" fill="hold" grpId="1" nodeType="withEffect">'
            f'<p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>{inner}</p:childTnLst></p:cTn></p:par>')


def write_timing(slide):
    ids, groups, built = Ids(), [], {}

    def register(shape, para):
        if shape._element.tag == qn('p:sp'):
            built.setdefault((shape.shape_id, 0), para is not None)

    def group(effects_xml, automatic):
        start = '<p:cond delay="indefinite"/>' + ('<p:cond evt="onBegin" delay="0"><p:tn val="2"/></p:cond>' if automatic else '')
        outer, inner = ids(), ids()
        return (f'<p:par><p:cTn id="{outer}" fill="hold"><p:stCondLst>{start}</p:stCondLst><p:childTnLst>'
                f'<p:par><p:cTn id="{inner}" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>'
                f'{effects_xml}</p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par>')

    def effects(items, first_type):
        out = ''
        for i, item in enumerate(items):
            shape, effect, delay, dur = item[:4]
            para = item[4] if len(item) > 4 else None
            register(shape, para)
            out += effect_xml(ids, shape.shape_id, effect, delay, dur, first_type if i == 0 else 'withEffect', para)
        return out

    if slide.auto or slide.loops:
        xml = effects(slide.auto, 'afterEffect')
        for shape, kind, path, dur in slide.loops:
            if shape._element.tag == qn('p:sp'):
                built[(shape.shape_id, 1)] = False
            xml += loop_xml(ids, shape.shape_id, kind, path, dur)
        groups.append(group(xml, True))
    for step in slide.clicks:
        groups.append(group(effects(step, 'clickEffect'), False))

    transition = {'fade': '<p:fade/>', 'push': '<p:push dir="l"/>', 'zoom': '<p:zoom dir="in"/>',
                  'wipe': '<p:wipe dir="r"/>', 'cover': '<p:cover dir="l"/>'}[slide.transition]
    root = slide.s._element
    root.append(etree.fromstring(f'<p:transition {NS} spd="med">{transition}</p:transition>'))
    if not groups:
        return
    builds = ''.join(f'<p:bldP spid="{sid}" grpId="{grp}" ' + ('build="p"/>' if by_para else 'animBg="1"/>')
                     for (sid, grp), by_para in built.items())
    timing = (f'<p:timing {NS}><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>'
              '<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>'
              + ''.join(groups) +
              '</p:childTnLst></p:cTn><p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst>'
              '<p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>'
              '</p:childTnLst></p:cTn></p:par></p:tnLst>'
              + (f'<p:bldLst>{builds}</p:bldLst>' if builds else '') + '</p:timing>')
    root.append(etree.fromstring(timing))


# ------------------------------------------------------------------ generated pictures
def rgb(hex_):
    return tuple(int(hex_[i:i + 2], 16) for i in (0, 2, 4))


def mix(a, b, t):
    return tuple(round(x + (y - x) * t) for x, y in zip(rgb(a), rgb(b)))


def radar_gif(w, h, cx, cy, R, strength, robot, frames=40):
    """The sweeping radar of the HTML version, on the exact slide background colour."""
    bg, cyan = '0B1220', '4FD1FF'
    colors = [mix(bg, cyan, i / 100) for i in range(101)] + [rgb('EEF4FF'), rgb('2B86D9')]
    pal = Image.new('P', (1, 1))
    pal.putpalette([v for c in colors for v in c] + list(rgb(bg)) * (256 - len(colors)))
    blips = [((i * 2.39996) % (2 * math.pi), .25 + ((i * 37) % 70) / 100) for i in range(26)]
    out = []
    for n in range(frames):
        a = (5.6 + n / frames * 2 * math.pi) % (2 * math.pi)
        im = Image.new('RGB', (w, h), rgb(bg))
        d = ImageDraw.Draw(im)
        for k in range(40):
            d.pieslice((cx - R, cy - R, cx + R, cy + R), math.degrees(a - (k + 1) * .03), math.degrees(a - k * .03) + .3,
                       fill=mix(bg, cyan, (1 - k / 40) * .12 * strength))
        ring = mix(bg, cyan, .16 * strength)
        for k in range(1, 5):
            r = R * k / 4
            d.ellipse((cx - r, cy - r, cx + r, cy + r), outline=ring, width=2)
        d.line((cx - R, cy, cx + R, cy), fill=ring)
        d.line((cx, cy - R, cx, cy + R), fill=ring)
        for ba, br in blips:
            age = (a - ba) % (2 * math.pi)
            u, v = cx + math.cos(ba) * R * br, cy + math.sin(ba) * R * br
            d.ellipse((u - 4.5, v - 4.5, u + 4.5, v + 4.5), fill=mix(bg, cyan, max(.07, 1 - age / 4) * strength))
        if robot:
            d.rectangle((cx - 17, cy - 22, cx + 17, cy + 22), fill=rgb('EEF4FF'))
            d.ellipse((cx - 9, cy - 15, cx + 9, cy + 3), fill=rgb('2B86D9'))
        out.append(im.quantize(palette=pal, dither=Image.Dither.NONE))
    buf = io.BytesIO()
    out[0].save(buf, 'GIF', save_all=True, append_images=out[1:], duration=125, loop=0)
    buf.seek(0)
    return buf


def scan_points(scan):
    return [None if not r else (r * math.cos(scan['a0'] + i * scan['inc']), r * math.sin(scan['a0'] + i * scan['inc']), r)
            for i, r in enumerate(scan['r'])]


W, H = 1120, 1000            # canvas of the scan pictures (shown at 582 x 520)


def scan_view(k, cx, cy):
    return lambda x, y: (cx - y * k, cy - x * k)


def on_slide(u, v):          # canvas pixel -> slide pixel
    return 72 + u * 582 / W, 142 + v * 520 / H


def png(image):
    buf = io.BytesIO()
    image.save(buf, 'PNG')
    buf.seek(0)
    return buf


def scan_base(scan, k, to):
    im = Image.new('RGB', (W, H), rgb('070C16'))
    d = ImageDraw.Draw(im)
    font = ImageFont.load_default(size=22)
    cx, cy = to(0, 0)
    for r in range(1, 5):
        d.ellipse((cx - r * k, cy - r * k, cx + r * k, cy + r * k), outline=rgb('1D2A44'), width=2)
        d.text((cx + 8, cy - r * k + 4), f'{r} m', font=font, fill=rgb('5D7095'))
    for p in scan_points(scan):
        if p:
            u, v = to(p[0], p[1])
            d.ellipse((u - 5, v - 5, u + 5, v + 5), fill=rgb('4FD1FF'))
    d.rectangle((cx - .16 * k, cy - .17 * k, cx + .16 * k, cy + .33 * k), fill=rgb('EEF4FF'))
    a = to(.34, 0)
    d.polygon([a, (cx + .14 * k, cy - .05 * k), (cx - .14 * k, cy - .05 * k)], fill=rgb('2B86D9'))
    return im


def heading_data():
    scan = DATA['nav']
    pts = [p for p in scan_points(scan) if p]

    def free(h):
        m = 8.0
        for x, y, _ in pts:
            u, v = math.cos(h) * x + math.sin(h) * y, -math.sin(h) * x + math.cos(h) * y
            if 0 < u < m and abs(v) < .32:
                m = u
        return m

    need = max(.35, min(1.0, scan['dist'] - .3))
    heads = [(math.radians(d), free(math.radians(d))) for d in range(-180, 180, 5)]
    wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
    best = min((h for h, f in heads if f >= need), key=lambda h: abs(wrap(h - scan['goal'])) + .3 * abs(h))
    return heads, need, best, free


# ================================================================== the deck
prs = Presentation()
prs.slide_width, prs.slide_height = E(1280), E(720)

# theme colours and fonts
theme_part = prs.slide_master.part.part_related_by(RT.THEME)
theme = etree.fromstring(theme_part.blob)
scheme = theme.find('.//' + qn('a:clrScheme'))
scheme.set('name', 'LiDAR')
for slot, value in PALETTE.items():
    node = scheme.find(qn('a:' + slot))
    for child in list(node):
        node.remove(child)
    etree.SubElement(node, qn('a:srgbClr')).set('val', value)
for tag in ('a:majorFont', 'a:minorFont'):
    theme.find('.//' + qn(tag)).find(qn('a:latin')).set('typeface', 'Calibri')
theme_part._blob = etree.tostring(theme)

master = prs.slide_master
clr = master.element.find(qn('p:clrMap'))
clr.set('bg1', 'dk1'); clr.set('tx1', 'lt1'); clr.set('bg2', 'dk2'); clr.set('tx2', 'lt2')
# dark background with a soft blue glow at the top right, as in the HTML
glow = (f'<p:bg {NS}><p:bgPr><a:gradFill rotWithShape="1"><a:gsLst>'
        '<a:gs pos="0"><a:srgbClr val="17284A"/></a:gs><a:gs pos="60000"><a:schemeClr val="dk1"/></a:gs>'
        '<a:gs pos="100000"><a:schemeClr val="dk1"/></a:gs></a:gsLst>'
        '<a:path path="circle"><a:fillToRect l="85000" t="0" r="15000" b="100000"/></a:path></a:gradFill>'
        '<a:effectLst/></p:bgPr></p:bg>')
cSld = master.element.find(qn('p:cSld'))
if cSld.find(qn('p:bg')) is not None:
    cSld.remove(cSld.find(qn('p:bg')))
cSld.insert(0, etree.fromstring(glow))
for holder in [master] + list(prs.slide_layouts):
    for shape in holder.placeholders:
        if shape._element.spPr.find(qn('a:xfrm')) is not None:
            x, y, w, h = shape.left, shape.top, shape.width, shape.height
            shape.left, shape.top, shape.width, shape.height = Emu(x * 4 // 3), y, Emu(w * 4 // 3), h
for shape in master.placeholders:
    if shape.placeholder_format.type == PP_PLACEHOLDER.TITLE:
        shape.left, shape.top, shape.width, shape.height = E(70), E(56), E(1140), E(54)

slides = []


def new(transition, section, layout=5):
    s = Slide(prs, layout, transition, section)
    slides.append(s)
    return s


def solid_background(s):
    f = s.s.background.fill
    f.solid()
    paint(f.fore_color, BG)


# ---------------------------------------------------------------- 1 title
s = new('fade', 0, layout=0)
solid_background(s)
picture(s.shapes, radar_gif(600, 600, 300, 300, 296, 1, True), 680, 0, 600, 600, rounded=0, alt='Balayage radar')
logo = s.group()
box(logo.shapes, 64, 40, 446, 122, fill='FFFFFF', line=None, radius=12)
picture(logo.shapes, MEDIA / 'logo_isetr.png', 82, 52, 410, 96.6, rounded=0, alt='ISET Radès')
s.on_entry(logo, 'fade', 0.1)
chip = box(s.shapes, 66, 184, 168, 28, fill='16324F', line=None, radius=14)
fill_text(chip.text_frame, 'RAPPORT DE PROJET', 13, color=CYAN, bold=True, align='c', anchor='m')
s.on_entry(chip, 'fade', 0.3)
title = s.title(['Robot mobile autonome', [('Détection d’objets par ', {}), ('LiDAR', {'color': CYAN})], 'et évitement d’obstacles'],
                64, 224, 880, 220, 62)
for i in range(3):
    s.auto.append((title, 'up', 450 + 280 * i, 800, i))
s.on_entry(text(s.shapes, 66, 462, 600, 34, 'ROS 2  ·  Gazebo  ·  Langage C', 24, color=MUTED), 'up', 1.45)
s.on_entry(text(s.shapes, 66, 530, 300, 20, 'RÉALISÉ PAR', 14, color=CYAN, bold=True, char_spacing=3), 'up', 1.65)
for i, (name, w) in enumerate((('Amine Essid', 150), ('Bachir Trabelsi', 180), ('Majdi Dridi', 146))):
    x = 64 + sum((150, 180, 146)[:i]) + 14 * i
    b = box(s.shapes, x, 560, w, 50, radius=12)
    fill_text(b.text_frame, name, 19, bold=True, align='c', anchor='m')
    s.on_entry(b, 'up', 1.75 + 0.15 * i)
sup = s.group()
text(sup.shapes, 916, 556, 300, 20, 'ENCADRÉ PAR', 14, color=ORANGE, bold=True, align='r', char_spacing=3)
text(sup.shapes, 916, 580, 300, 34, 'M. Abidi', 26, bold=True, align='r')
s.on_entry(sup, 'right', 2.25)
s.on_entry(text(s.shapes, 66, 668, 500, 22, 'Année universitaire 2026 – 2027', 15, color=DIM), 'fade', 2.45)

# ---------------------------------------------------------------- 2 plan
s = new('push', 0)
s.header('Sommaire', 'Plan de la présentation')
s.on_entry(box(s.shapes, 108, 192, 3, 420, fill=LINE, line=None, radius=0), 'fade', 0.2)
for i, name in enumerate(('Contexte', 'Problématique et objectifs', 'Technologies utilisées', 'Conception et algorithmes',
                          'Réalisation et démonstration', 'Résultats et perspectives')):
    g = s.group()
    num(g.shapes, 88, 170 + 80 * i, i + 1)
    text(g.shapes, 156, 170 + 80 * i, 520, 42, name, 28, bold=True, anchor='m')
    s.on_entry(g, 'left', 0.25 + 0.15 * i)
s.on_entry(picture(s.shapes, MEDIA / 'chase.jpg', 700, 200, 510, 318.75, alt='Le robot dans l’entrepôt'), 'zoom', 0.6)


def chapter(number, title_text, color, items):
    s = new('cover' if number % 2 else 'wipe', number, layout=2)
    for x, y, d, delay in ((30, 100, 520, .15), (110, 180, 360, .3)):
        ring = box(s.shapes, x, y, d, d, fill=None, line=color, width=2, shape=MSO_SHAPE.OVAL, radius=0)
        alpha = etree.SubElement(ring.line._get_or_add_ln().find(qn('a:solidFill'))[0], qn('a:alpha'))
        alpha.set('val', '22000')
        s.on_entry(ring, 'zoom', delay)
    s.on_entry(text(s.shapes, 70, 225, 420, 270, f'0{number}', 250, color=color, bold=True, align='c', anchor='m'), 'left', 0.2)
    lines = title_text.count('\n') + 1
    top = 248 if lines == 2 else 318
    s.on_entry(text(s.shapes, 520, top - 34, 400, 22, f'CHAPITRE {number}', 16, color=color, bold=True, char_spacing=4), 'up', 0.35)
    s.on_entry(s.title(title_text, 518, top, 700, 68 * lines, 60), 'right', 0.45)
    s.on_entry(box(s.shapes, 520, 412, 200, 6, fill=color, line=None, radius=3), 'wipe', 0.7)
    x = 520
    for i, item in enumerate(items):
        w = 34 + len(item) * 8.2
        if x + w > 1230:
            x = 520
        b = box(s.shapes, x, 448, w, 40, radius=20)
        fill_text(b.text_frame, item, 17, color=MUTED, align='c', anchor='m')
        s.on_entry(b, 'up', 0.85 + 0.15 * i)
        x += w + 12
    dots = s.group()
    for k in range(6):
        box(dots.shapes, 478 + 56 * k, 666, 44, 6, fill=color if k + 1 == number else ('4A6190' if k + 1 < number else LINE),
            line=None, radius=3)
    s.on_entry(dots, 'fade', 1.2)


# ---------------------------------------------------------------- chapter 1
chapter(1, 'Contexte', CYAN, ['La robotique mobile', 'La boucle d’un robot autonome'])

s = new('push', 1)
s.header('Contexte', 'La robotique mobile dans l’entrepôt')
for i, para in enumerate((
        'Les robots transportent, inventorient et desservent les postes de travail.',
        [('Ils partagent l’espace avec des équipements ', {}), ('et des personnes', {'bold': True}), ('.', {})],
        'Tester sur un robot réel est coûteux et risqué.',
        [('La ', {}), ('simulation', {'bold': True, 'color': CYAN}), (' permet d’essayer, de répéter et de mesurer.', {})])):
    g = s.group()
    box(g.shapes, 74, 192 + 92 * i, 10, 10, fill=CYAN, line=None, radius=3)
    text(g.shapes, 100, 182 + 92 * i, 470, 66, [para], 21)
    s.click((g, 'left'))
s.on_entry(picture(s.shapes, MEDIA / 'corner.jpg', 615, 175, 595, 353.3, alt='Entrepôt simulé sous Gazebo'), 'right', 0.3)
s.on_entry(text(s.shapes, 615, 542, 595, 22, 'Notre entrepôt simulé sous Gazebo', 15, color=MUTED, align='c'), 'fade', 0.8)

s = new('fade', 1)
s.header('Contexte', 'Un robot autonome : une boucle')


def node(s, x, y, name, sub, color=BLUE, w=210, h=92):
    b = box(s.shapes, x, y, w, h, line=color, width=2)
    fill_text(b.text_frame, [[(name, {'bold': True})], [(sub, {'size': 14, 'color': MUTED})]], 20, align='c', anchor='m')
    return b


first = s.on_entry(node(s, 150, 235, 'Perception', 'LiDAR · odométrie'), 'zoom', 0.2)
a1 = line(s.shapes, 366, 281, 529, 281, CYAN, dash=True, tail=True)
s.click((a1, 'wipe'), (node(s, 535, 235, 'Décision', 'programme en C'), 'up', 0.25))
a2 = line(s.shapes, 751, 281, 909, 281, CYAN, dash=True, tail=True)
s.click((a2, 'wipe'), (node(s, 915, 235, 'Action', 'roues motrices'), 'up', 0.25))
a3 = s.group()
line(a3.shapes, 1020, 333, 1020, 486, CYAN, dash=True)
line(a3.shapes, 1020, 486, 751, 486, CYAN, dash=True, tail=True)
s.click((a3, 'fade'), (node(s, 535, 440, 'Environnement', 'entrepôt simulé', GREEN), 'up', 0.25))
a4 = s.group()
line(a4.shapes, 529, 486, 255, 486, CYAN, dash=True)
line(a4.shapes, 255, 486, 255, 333, CYAN, dash=True, tail=True)
s.click((a4, 'fade'), (text(s.shapes, 0, 585, 1280, 32, [[('La boucle se répète ', {}), ('10 fois par seconde', {'bold': True, 'color': INK}), ('.', {})]],
                            23, color=MUTED, align='c'), 'up', 0.25))

# ---------------------------------------------------------------- chapter 2
chapter(2, 'Problématique\net objectifs', ORANGE, ['La question posée', 'Nos six objectifs'])

s = new('zoom', 2)
faint = Image.new('RGBA', (1280, 720), (0, 0, 0, 0))
d = ImageDraw.Draw(faint)
for p in scan_points(DATA['scan']):
    if p:
        u, v = 640 - p[1] * 120, 420 - p[0] * 120
        d.ellipse((u - 3.5, v - 3.5, u + 3.5, v + 3.5), fill=rgb('4FD1FF') + (85,))
s.on_entry(picture(s.shapes, png(faint), 0, 0, 1280, 720, rounded=0, alt='Points d’un balayage LiDAR'), 'wheel', 0.1, 2.0)
s.on_entry(text(s.shapes, 72, 32, 600, 20, 'PROBLÉMATIQUE', 14, color=CYAN, bold=True, char_spacing=3), 'fade')
s.on_entry(s.title([[('Comment, avec un seul ', {}), ('LiDAR 2D', {'color': CYAN}), (' et l’odométrie, permettre à un robot de ', {}),
                     ('repérer des objets', {'color': ORANGE}), (', de les ', {}), ('rejoindre', {'color': GREEN}),
                     (' et d’', {}), ('éviter les obstacles', {'color': YELLOW}), (' ?', {})]],
                   140, 170, 1000, 260, 46, align='c', anchor='m'), 'up', 0.3)
for i, (head, sub) in enumerate((('Pas de couleur', 'ni de texture'), ('Un seul plan', 'à 24 cm du sol'),
                                 ('Obstacles mobiles', 'ouvriers et chariot'))):
    g = s.group()
    b = box(g.shapes, 190 + 310 * i, 490, 280, 100)
    fill_text(b.text_frame, [[(head, {'bold': True})], [(sub, {'size': 17, 'color': MUTED})]], 21, align='c', anchor='m')
    s.click(g)

s = new('push', 2)
s.header('Objectifs', 'Ce que nous voulions réaliser')
for i, (x, y, head, body) in enumerate((
        (72, 170, 'Construire le monde', 'Un entrepôt réaliste sous Gazebo avec des obstacles mobiles.'),
        (459, 170, 'Modéliser le robot', 'Entraînement différentiel et LiDAR sur 360°.'),
        (846, 170, 'Connecter à ROS 2', 'Échanger capteurs et commandes à travers un pont.'),
        (72, 405, 'Programmer en C', 'Détecter, rejoindre, contourner et explorer.'),
        (459, 405, 'Cartographier', 'Construire la carte par SLAM et l’explorer seul.'),
        (846, 405, 'Mesurer', 'Évaluer le comportement avec des indicateurs objectifs.'))):
    s.click(card(s, x, y, 362, 210, head, body, badge=i + 1))

# ---------------------------------------------------------------- chapter 3
chapter(3, 'Technologies\nutilisées', GREEN, ['ROS 2, Gazebo, C', 'LiDAR et robot différentiel'])

s = new('wipe', 3)
s.header('Technologies', 'Les outils choisis')
for i, (x, w, color, tag, name, strong, body) in enumerate((
        (72, 266, BLUE, 'Intergiciel', 'ROS 2', 'Lyrical Luth.', 'Nœuds, topics, publication et abonnement, fichiers de lancement.'),
        (360, 266, ORANGE, 'Simulateur', 'Gazebo', 'Sim 10.', 'Physique, capteurs simulés et mondes décrits au format SDF.'),
        (648, 266, GREEN, 'Langage', 'C + rclc', 'rclc 6.3.', 'Proche de l’embarqué ; portable vers micro-ROS.'),
        (936, 272, CYAN, 'Capteur', 'LiDAR 2D', '360 mesures à 10 Hz.', 'Portée de 0,1 à 10 m.'))):
    g = s.group()
    box(g.shapes, x, 180, w, 390, line=color, width=2)
    t = box(g.shapes, x + 22, 204, 112, 28, fill='16324F', line=None, radius=14)
    fill_text(t.text_frame, tag, 14, color=CYAN, bold=True, align='c', anchor='m')
    text(g.shapes, x + 22, 256, w - 44, 44, name, 34, bold=True)
    text(g.shapes, x + 22, 318, w - 44, 200, [[(strong, {'bold': True, 'color': INK})], body], 18, color=MUTED, spacing=1.1)
    s.on_entry(g, 'up', 0.3 + 0.15 * i)
s.on_entry(text(s.shapes, 0, 602, 1280, 26, 'SLAM Toolbox · RViz 2 · Ubuntu 26.04 · GCC 15 · CMake · Git et GitHub', 18, color=MUTED, align='c'), 'fade', 1.1)

s = new('push', 3)
s.header('Principes', 'LiDAR et robot différentiel')
g = s.group()
box(g.shapes, 72, 170, 556, 450)
text(g.shapes, 94, 190, 512, 28, 'Le LiDAR mesure des distances', 21, bold=True)
text(g.shapes, 94, 228, 512, 26, [[('Chaque mesure (r', {}), ('i', {'sub': True}), (', θ', {}), ('i', {'sub': True}),
                                    (') devient un point autour du robot.', {})]], 16.5, color=MUTED)
for u, v in ((120, 70), (175, 45), (255, 38), (335, 45), (392, 70), (440, 130), (70, 130)):
    line(g.shapes, 350, 470, 95 + u, 270 + v, CYAN, width=1.5, dash=True)
    box(g.shapes, 89 + u, 264 + v, 12, 12, fill=CYAN, line=None, shape=MSO_SHAPE.OVAL, radius=0)
box(g.shapes, 328, 466, 44, 52, fill=INK, line=None, radius=8)
box(g.shapes, 340, 466, 20, 20, fill=BLUE, line=None, shape=MSO_SHAPE.OVAL, radius=0)
text(g.shapes, 94, 550, 512, 36, [[('x', {}), ('i', {'sub': True}), (' = r', {}), ('i', {'sub': True}), (' cos θ', {}), ('i', {'sub': True}),
                                   ('      y', {}), ('i', {'sub': True}), (' = r', {}), ('i', {'sub': True}), (' sin θ', {}),
                                   ('i', {'sub': True})]], 27, bold=True, align='c')
s.on_entry(g, 'left', 0.25)
g = s.group()
box(g.shapes, 652, 170, 556, 450)
text(g.shapes, 674, 190, 512, 28, 'Deux roues motrices', 21, bold=True)
text(g.shapes, 674, 228, 512, 26, 'La différence de vitesse des roues fait tourner le robot.', 16.5, color=MUTED)
box(g.shapes, 855, 340, 150, 120, fill=INK, line=None, radius=18)
box(g.shapes, 880, 312, 80, 24, fill=ORANGE, line=None, radius=8)
box(g.shapes, 880, 464, 80, 24, fill=ORANGE, line=None, radius=8)
line(g.shapes, 964, 324, 1112, 324, ORANGE, width=4, dash=True, tail=True)
line(g.shapes, 964, 476, 1058, 476, ORANGE, width=4, dash=True, tail=True)
text(g.shapes, 1120, 310, 60, 28, [[('ω', {}), ('d', {'sub': True})]], 22)
text(g.shapes, 1066, 462, 60, 28, [[('ω', {}), ('g', {'sub': True})]], 22)
line(g.shapes, 826, 324, 826, 476, MUTED, width=2, head=True, tail=True)
text(g.shapes, 796, 386, 22, 28, 'L', 22, color=MUTED)
text(g.shapes, 674, 550, 512, 36, [[('v = r(ω', {}), ('d', {'sub': True}), ('+ω', {}), ('g', {'sub': True}), (')/2      ω = r(ω', {}),
                                    ('d', {'sub': True}), ('−ω', {}), ('g', {'sub': True}), (')/L', {})]], 27, bold=True, align='c')
s.on_entry(g, 'right', 0.4)

# ---------------------------------------------------------------- chapter 4
chapter(4, 'Conception\net algorithmes', YELLOW, ['Architecture', 'Environnement et robot', 'Détection et navigation', 'SLAM et exploration'])

s = new('fade', 4)
s.header('Conception', 'Architecture logicielle')
gz = s.on_entry(node(s, 110, 250, 'Gazebo', 'entrepôt, robot, capteurs', GREEN), 'zoom', 0.2)
bridge = s.on_entry(node(s, 505, 250, 'ros_gz_bridge', 'traduction des messages'), 'zoom', 0.35)
s.click((line(s.shapes, 326, 296, 499, 296, GREEN, dash=True, head=True, tail=True), 'fade'))
g = s.group()
line(g.shapes, 721, 266, 929, 266, CYAN, dash=True, tail=True)
text(g.shapes, 721, 232, 208, 24, '/lidar/scan · /odom', 17, color=CYAN, align='c')
s.click((g, 'wipe'), (node(s, 935, 250, 'object_seeker', 'nœud C · décision', CYAN), 'up', 0.25))
g = s.group()
line(g.shapes, 929, 328, 721, 328, ORANGE, dash=True, tail=True)
text(g.shapes, 721, 340, 208, 24, '/cmd_vel', 17, color=ORANGE, align='c')
s.click((g, 'fade'))
g = s.group()
line(g.shapes, 580, 346, 580, 480, YELLOW, dash=True, tail=True)
line(g.shapes, 640, 480, 640, 346, YELLOW, dash=True, tail=True)
text(g.shapes, 460, 402, 106, 24, 'positions', 17, color=YELLOW, align='r')
text(g.shapes, 655, 402, 106, 24, 'vitesses', 17, color=YELLOW)
s.click((g, 'fade'), (node(s, 505, 486, 'traffic', 'nœud C · ouvriers et chariot', YELLOW), 'up', 0.25))
s.click(text(s.shapes, 800, 500, 400, 100, [[('Le programme de décision ne reçoit que le ', {}), ('LiDAR', {'bold': True, 'color': INK}),
                                             (' et l’', {}), ('odométrie', {'bold': True, 'color': INK}),
                                             (' : aucune position « magique » du simulateur.', {})]], 19, color=MUTED, spacing=1.15))

s = new('zoom', 4)
s.header('Conception', 'L’environnement : 20 × 14 m')
s.on_entry(picture(s.shapes, MEDIA / 'top.jpg', 72, 142, 756, 519.75, alt='Vue de dessus de l’entrepôt'), 'zoom', 0.2)
F = 480 / math.tan(0.6674 / 2)


def top_px(x, y, z):        # world metres -> slide pixel on the top view picture
    k = 756 / 960
    return 72 + (480 + F * x / (30 - z)) * k, 142 + (330 - F * y / (30 - z)) * k


def ring_group(s, color, spots):
    g = s.group()
    for (x, y), r in spots:
        box(g.shapes, x - r, y - r, 2 * r, 2 * r, fill=None, line=color, width=4, shape=MSO_SHAPE.OVAL, radius=0)
    return g


racks = s.group()
for cx in (-3.6, 3.6):
    for cy in (-4.6, -2.2, 2.2, 4.6):
        x1, y1 = top_px(cx - 2.3, cy + 0.6, 1.2)
        x2, y2 = top_px(cx + 2.3, cy - 0.6, 1.2)
        box(racks.shapes, x1, y1, x2 - x1, y2 - y1, fill=None, line=CYAN, width=3, radius=7)
movers = ring_group(s, YELLOW, [(top_px(-4.5, 1.0, 1), 19), (top_px(-5.0, 3.4, 1), 19), (top_px(4.5, -1.0, .3), 19)])
targets = ring_group(s, GREEN, [(top_px(x, y, .5), 13) for x in (-6.5, 6.5) for y in (-1.95, 1.95)] +
                     [(top_px(x, y, .5), 28) for x, y in ((8.4, 3.0), (8.6, 4.4), (-8.2, -4.6), (-8.4, 4.8))] +
                     [(top_px(0, y, .5), 17) for y in (-5.6, 5.6)])
for overlay, y, color, head, body in (
        (racks, 142, CYAN, '8 rayonnages', 'Cartons sur palettes, allées de 1,6 à 3,6 m.'),
        (movers, 272, YELLOW, 'Éléments mobiles', '2 ouvriers et 1 chariot ; ils s’arrêtent si le robot est devant eux.'),
        (targets, 402, GREEN, 'Objets à trouver', 'Poteaux, piles de palettes et fûts.'),
        (None, 532, ORANGE, 'Généré par script', 'L’agencement se modifie dans un seul fichier.')):
    c = card(s, 860, y, 348, 116, head, body, border=color)
    s.click(*([(overlay, 'fade')] if overlay is not None else []), (c, 'right'))

s = new('push', 4)
s.header('Conception', 'Le robot simulé')
s.on_entry(picture(s.shapes, MEDIA / 'chase.jpg', 72, 170, 640, 400, alt='Le robot simulé'), 'left', 0.25)
for y, head, body in ((170, 'Châssis', '0,50 × 0,32 m, 5 kg, avec une roue libre à l’arrière.'),
                      (283, 'Roues motrices', 'Rayon 0,1 m, écartement 0,4 m.'),
                      (396, 'LiDAR', 'À 0,24 m du sol, 360°, 10 balayages par seconde.'),
                      (509, 'Vitesses maximales', '0,4 m/s en translation, 0,9 rad/s en rotation.')):
    s.click((card(s, 750, y, 458, 100, head, body), 'right'))

s = new('wipe', 4)
s.header('Algorithmes', 'À chaque balayage, quatre étapes')
for i, (x, w, head, body) in enumerate((
        (72, 262, 'Détecter', 'Regrouper les points voisins et garder les petits groupes isolés.'),
        (363, 262, 'Suivre', 'Mémoriser chaque objet et écarter ceux qui bougent.'),
        (654, 262, 'Naviguer', 'Choisir le cap libre le plus proche de la direction du but.'),
        (945, 263, 'Explorer', 'Sans objet en vue, aller vers les zones peu visitées.'))):
    s.click(card(s, x, 205, w, 230, head, body, badge=i + 1, title_size=27, body_size=17))
g = s.group()
for x, color, name in ((192, BLUE, 'Recherche'), (532, ORANGE, 'Approche'), (872, GREEN, 'Pause 2 s')):
    b = box(g.shapes, x, 520, 220, 60, line=color, width=3, radius=30)
    fill_text(b.text_frame, name, 21, bold=True, align='c', anchor='m')
line(g.shapes, 416, 550, 528, 550, MUTED, width=2, dash=True, tail=True)
line(g.shapes, 756, 550, 868, 550, MUTED, width=2, dash=True, tail=True)
line(g.shapes, 982, 582, 982, 612, MUTED, width=2, dash=True)
line(g.shapes, 982, 612, 302, 612, MUTED, width=2, dash=True)
line(g.shapes, 302, 612, 302, 584, MUTED, width=2, dash=True, tail=True)
text(g.shapes, 416, 524, 112, 20, 'objet confirmé', 14, color=MUTED, align='c')
text(g.shapes, 756, 524, 112, 20, 'atteint', 14, color=MUTED, align='c')
s.click(g)

# -------- detection, on a real scan
s = new('fade', 4)
s.header('Algorithmes · 1', 'Détecter un objet')
scan, K = DATA['scan'], 190
to = scan_view(K, 560, 680)
s.on_entry(picture(s.shapes, png(scan_base(scan, K, to)), 72, 142, 582, 520, alt='Balayage LiDAR réel'), 'zoom', 0.2)
cap = box(s.shapes, 82, 626, 266, 26, fill='070C16', line=None, radius=6)
fill_text(cap.text_frame, 'Balayage réel enregistré à t = 17 s', 14, color=MUTED, align='c', anchor='m')
s.on_entry(cap, 'fade', 1.0)
pts = scan_points(scan)
tx, ty = scan['dist'] * math.cos(scan['goal']), scan['dist'] * math.sin(scan['goal'])
obj = [(i, p) for i, p in enumerate(pts) if p and math.hypot(p[0] - tx, p[1] - ty) < .3]
ox, oy = on_slide(*to(sum(p[0] for _, p in obj) / len(obj), sum(p[1] for _, p in obj) / len(obj)))
PX = K * 582 / W            # slide pixels per metre
links = Image.new('RGBA', (W, H), (0, 0, 0, 0))
d = ImageDraw.Draw(links)
last = None
for p in pts:
    if p and last and math.hypot(p[0] - last[0], p[1] - last[1]) < .25:
        d.line([to(last[0], last[1]), to(p[0], p[1])], fill=rgb('4FD1FF') + (150,), width=6)
    last = p
step1 = picture(s.shapes, png(links), 72, 142, 582, 520, rounded=0, alt='Points reliés')
step2 = s.group()
for _, p in obj:
    u, v = on_slide(*to(p[0], p[1]))
    box(step2.shapes, u - 4, v - 4, 8, 8, fill=ORANGE, line=None, shape=MSO_SHAPE.OVAL, radius=0)
step3 = s.group()
for i in (obj[0][0] - 1, obj[-1][0] + 1):
    a, r = scan['a0'] + i * scan['inc'], scan['r'][i] or 4.5
    u, v = to(r * math.cos(a), r * math.sin(a))
    u0, v0 = to(0, 0)
    t = min(1.0, v0 / max(v0 - v, 1e-6))       # keep the ray inside the picture
    line(step3.shapes, *on_slide(u0, v0), *on_slide(u0 + (u - u0) * t, v0 + (v - v0) * t), YELLOW, width=1.5, dash=True)
r4 = .45 * PX
step4 = box(s.shapes, ox - r4, oy - r4, 2 * r4, 2 * r4, fill=None, line=GREEN, width=2.5, shape=MSO_SHAPE.OVAL, radius=0)
step5 = s.group()
r5 = .2 * PX
box(step5.shapes, ox - r5, oy - r5, 2 * r5, 2 * r5, fill=None, line=ORANGE, width=4, shape=MSO_SHAPE.OVAL, radius=0)
text(step5.shapes, ox + r4 + 8, oy - 13, 90, 26, 'objet', 21, color=ORANGE, bold=True)
for k, (overlay, head, body) in enumerate((
        (step1, 'Regrouper', 'Deux points voisins sont liés s’ils sont à moins de 0,25 m.'),
        (step2, 'Taille', 'Au moins 3 points, largeur entre 0,10 et 1,50 m.'),
        (step3, 'Entièrement visible', 'De chaque côté, la mesure voisine est plus loin d’au moins 0,30 m.'),
        (step4, 'Isolé', 'Aucun autre point à moins de 0,45 m.'),
        (step5, '→ C’est un objet', 'Ici un poteau, à 2 m devant le robot.'))):
    c = card(s, 690, 146 + 103 * k, 518, 94, head, body, border=ORANGE if k == 4 else LINE,
             title_color=ORANGE if k == 4 else INK, body_size=16)
    s.click((overlay, 'fade'), (c, 'right'))

# -------- moving or not
s = new('push', 4)
s.header('Algorithmes · 2', 'Fixe ou mobile ?')
s.on_entry(box(s.shapes, 72, 170, 620, 450), 'left', 0.2)
for y in (320, 485):
    s.on_entry(line(s.shapes, 94, y, 670, y, LINE, width=1), 'fade', 0.3)
for y, label, color in ((188, 'Objet fixe → confirmé', GREEN), (336, 'Ouvrier → ignoré', RED), (500, 'Robot', CYAN)):
    s.on_entry(text(s.shapes, 94, y, 400, 28, label, 21, color=color, bold=True), 'fade', 0.4)
still = box(s.shapes, 360, 244, 44, 44, fill=GREEN, line=None, shape=MSO_SHAPE.OVAL, radius=0)
walker = box(s.shapes, 130, 397, 44, 44, fill=RED, line=None, shape=MSO_SHAPE.OVAL, radius=0)
s.on_entry(still, 'fade', 0.5)
s.on_entry(walker, 'fade', 0.5)
s.loops.append((still, 'pulse', '', 800))
s.loops.append((walker, 'move', f'M 0 0 L {460 / 1280:.4f} 0 E', 3000))
s.on_entry(box(s.shapes, 358, 540, 48, 40, fill=INK, line=None, radius=8), 'fade', 0.5)
for y, head, body, color, tcolor in ((170, 'Vitesse apparente', 'Mesurée sur 1,5 s : au-delà de 0,22 m/s, l’élément est marqué mobile.', LINE, INK),
                                     (316, 'Confirmation', 'Il faut 2 s d’immobilité avant de le prendre comme but.', LINE, INK),
                                     (462, 'Le piège', 'Les ouvriers s’arrêtent devant le robot. On décide donc à plus de 1,6 m.', YELLOW, YELLOW)):
    s.click((card(s, 720, y, 488, 128, head, body, border=color, title_color=tcolor), 'right'))

# -------- choosing the heading, on a real scan
s = new('zoom', 4)
s.header('Algorithmes · 3', 'Choisir le bon cap')
scan, K = DATA['nav'], 230
to = scan_view(K, 560, 720)
s.on_entry(picture(s.shapes, png(scan_base(scan, K, to)), 72, 142, 582, 520, alt='Balayage LiDAR réel'), 'zoom', 0.2)
heads, need, best, free = heading_data()
fan = Image.new('RGBA', (W, H), (0, 0, 0, 0))
d = ImageDraw.Draw(fan)
for h, f in heads:
    r = min(f, 1.8)
    d.line([to(0, 0), to(r * math.cos(h), r * math.sin(h))], fill=rgb('22D3A5') + (190,) if f >= need else rgb('FF6B6B') + (120,), width=4)
fan_pic = picture(s.shapes, png(fan), 72, 142, 582, 520, rounded=0, alt='Distances libres pour chaque cap')


def ray(h, length):
    return (*on_slide(*to(0, 0)), *on_slide(*to(length * math.cos(h), length * math.sin(h))))


blocked = s.group()
line(blocked.shapes, *ray(scan['goal'], min(scan['dist'], 2.8)), YELLOW, width=4, dash=True)
f = free(scan['goal'])
u, v = on_slide(*to(f * math.cos(scan['goal']), f * math.sin(scan['goal'])))
line(blocked.shapes, u - 10, v - 10, u + 10, v + 10, RED, width=5)
line(blocked.shapes, u - 10, v + 10, u + 10, v - 10, RED, width=5)
chosen = s.group()
line(chosen.shapes, *ray(best, 2.2), ORANGE, width=7, tail=True)
u, v = on_slide(*to(2.3 * math.cos(best), 2.3 * math.sin(best)))
text(chosen.shapes, u + 14, v - 6, 140, 26, 'cap choisi', 20, color=ORANGE, bold=True)
g = s.group()
box(g.shapes, 690, 155, 518, 168)
text(g.shapes, 712, 173, 474, 26, '1. Tester tous les 5°', 21, bold=True)
text(g.shapes, 712, 209, 474, 54, 'Pour chaque cap, la distance libre dans un couloir de la largeur du robot.', 16.5, color=MUTED)
text(g.shapes, 712, 276, 474, 30, 'd(h) = min { x′ : x′ > 0, |y′| < w }', 22)
s.click((fan_pic, 'wheel'), (g, 'right'))
s.click((blocked, 'fade'), (card(s, 690, 340, 518, 108, '2. La route directe est bouchée',
                                 'La direction de l’objet n’offre pas assez de place.', border=YELLOW, title_color=YELLOW), 'right'))
g = s.group()
box(g.shapes, 690, 465, 518, 150, line=ORANGE, width=1.5)
text(g.shapes, 712, 483, 474, 26, '3. Meilleur compromis', 21, bold=True, color=ORANGE)
text(g.shapes, 712, 519, 474, 24, 'Parmi les caps libres, on minimise :', 16.5, color=MUTED)
text(g.shapes, 712, 560, 474, 34, [[('J(h) = |h − h', {}), ('but', {'sub': True}), ('| + 0,3 |h − h', {}), ('préc', {'sub': True}), ('|', {})]], 22)
s.click((chosen, 'wipeup'), (g, 'right'))

s = new('push', 4)
s.header('Algorithmes · 4', 'Cartographier : le SLAM')
s.on_entry(picture(s.shapes, MEDIA / 'carte_slam.png', 72, 160, 620, 432.5, alt='Carte de l’entrepôt construite par SLAM'), 'zoom', 0.2)
s.on_entry(text(s.shapes, 72, 604, 620, 24, 'Blanc : libre · noir : obstacle · gris : inconnu', 17, color=MUTED, align='c'), 'fade', 0.6)
for i, (head, body) in enumerate([('1. Recaler', 'Superposer chaque nouveau balayage à la carte déjà construite.'), ('2. Corriger', 'La différence avec l’odométrie donne la vraie position.'), ('3. Boucler', 'Un lieu déjà vu est reconnu : l’erreur accumulée est répartie.')]):
    s.click(card(s, 724, 160 + 145 * i, 484, 125, head, body))
s.click(text(s.shapes, 724, 600, 484, 52, [[('SLAM Toolbox', {'bold': True, 'color': CYAN}),
                                            (' publie la carte et la correction map → odom.', {})]], 18, color=MUTED))

s = new('wipe', 4)
s.header('Algorithmes · 5', 'Explorer seul : aller vers l’inconnu')
s.on_entry(picture(s.shapes, MEDIA / 'frontiere.png', 72, 160, 620, 432.5, alt='Carte partielle, frontières et chemin prévu'), 'zoom', 0.2)
s.on_entry(text(s.shapes, 72, 604, 620, 24, [[('Orange', {'bold': True, 'color': ORANGE}), (' : frontières · ', {}),
                                              ('bleu', {'bold': True, 'color': CYAN}), (' : chemin prévu', {})]], 17, color=MUTED, align='c'), 'fade', 0.6)
for i, (head, body) in enumerate([('Frontière', 'Une zone libre qui touche une zone encore inconnue.'), ('Chemin', 'Un parcours en largeur de la carte trouve la plus proche.'), ('Évitement', 'Le LiDAR contourne ce qui se présente, comme pour la recherche.'), ('Fin', 'Plus aucune frontière accessible : la carte est complète.')]):
    s.click(card(s, 724, 160 + 118 * i, 484, 104, head, body))

# ---------------------------------------------------------------- chapter 5
chapter(5, 'Réalisation\net démonstration', BLUE, ['Le code en C', 'Le robot en action', 'La trajectoire', 'Exploration et jeu'])

CODE = [
    [('static float', 'k'), (' free_distance(', ''), ('float', 'k'), (' heading, ', ''), ('float', 'k'), (' half_width)', '')],
    [('{', '')],
    [('    ', ''), ('float', 'k'), (' c = cosf(heading), s = sinf(heading), nearest = ', ''), ('8.0f', 'n'), (';', '')],
    [('    ', ''), ('for', 'k'), (' (', ''), ('int', 'k'), (' i = ', ''), ('0', 'n'), ('; i < beams; i++) {', '')],
    [('        ', ''), ('if', 'k'), (' (!valid[i])', '')],
    [('            ', ''), ('continue', 'k'), (';', '')],
    [('        ', ''), ('float', 'k'), (' x =  c * hit[i].x + s * hit[i].y;', '')],
    [('        ', ''), ('float', 'k'), (' y = -s * hit[i].x + c * hit[i].y;', '')],
    [('        ', ''), ('if', 'k'), (' (x > ', ''), ('0.0f', 'n'), (' && x < nearest && fabsf(y) < half_width)', '')],
    [('            nearest = x;', '')],
    [('    }', '')],
    [('    ', ''), ('return', 'k'), (' nearest;', '')],
    [('}', '')],
]
s = new('push', 5)
s.header('Réalisation', 'Le cœur de l’évitement, en C')
s.on_entry(box(s.shapes, 72, 160, 800, 470), 'left', 0.25)
marks = []
for lines_ in ((3, 4, 5, 6), (7, 8), (9, 10, 12)):
    g = s.group()
    for n in lines_:
        box(g.shapes, 80, 182 + 32 * (n - 1), 784, 31, fill='1C3A5C', line=None, radius=4)
    marks.append(g)
tint = {'k': CYAN, 'n': YELLOW, '': INK}
code = text(s.shapes, 100, 176, 760, 32 * len(CODE), [[(t, {'color': tint[c], 'bold': c == 'k'}) for t, c in row] for row in CODE],
            17, font=MONO)
for p in code.text_frame.paragraphs:
    p.line_spacing = Pt(24)                  # exactly 32 px, to match the highlight bands
s.on_entry(code, 'fade', 0.35)
previous = None
for mark, y, head, body in zip(marks, (200, 340, 480), ('Chaque mesure', 'Rotation', 'Couloir'),
                               ('On parcourt les points valides du balayage.', 'Le point est exprimé dans l’axe du cap testé.',
                                'On garde l’obstacle le plus proche devant.')):
    c = card(s, 896, y, 312, 124, head, body)
    s.click(*([(previous, 'hide')] if previous is not None else []), (mark, 'fade'), (c, 'right'))
    previous = mark

s = new('cover', 5)
s.header('Démonstration', 'Le robot en action')
s.on_entry(picture(s.shapes, MEDIA / 'drive.gif', 128, 148, 1024, 448, alt='Le robot et la vue LiDAR (animation)'), 'zoom', 0.3)
s.on_entry(text(s.shapes, 0, 614, 1280, 26, [[('À gauche, la caméra qui suit le robot ; à droite, ce que voit le LiDAR. Le cercle ', {}),
                                              ('orange', {'bold': True, 'color': ORANGE}), (' marque l’objet visé.', {})]],
                18, color=MUTED, align='c'), 'up', 0.7)

s = new('fade', 5)
s.header('Démonstration', 'La trajectoire réelle d’un essai')
s.on_entry(picture(s.shapes, MEDIA / 'route.gif', 72, 142, 756, 519.75, alt='Trajet rejoué sur la vue de dessus (animation)'), 'fade', 0.2)
for y, label, value, color, delay in ((190, 'Temps simulé', '170 s', INK, .5), (350, 'Objets atteints', '6', GREEN, .7)):
    g = s.group()
    box(g.shapes, 870, y, 338, 136)
    text(g.shapes, 870, y + 18, 338, 24, label, 17, color=MUTED, align='c')
    text(g.shapes, 870, y + 46, 338, 78, value, 62, color=color, bold=True, align='c')
    s.on_entry(g, 'zoom', delay)
s.on_entry(text(s.shapes, 870, 520, 338, 80, '2 poteaux, 2 piles de palettes et 2 fûts. Tracé rejoué à partir des positions enregistrées.',
                17, color=MUTED, spacing=1.15), 'up', 0.9)

s = new('push', 5)
s.header('Démonstration', 'Exploration autonome')
s.on_entry(picture(s.shapes, MEDIA / 'exploration.png', 72, 165, 1136, 1136 * EXPLO_RATIO, alt='Trois étapes de l’exploration'), 'zoom', 0.2)
g = s.group()
b = box(g.shapes, 72, 500, 1136, 76)
fill_text(b.text_frame, '257 m² en 350 s. Trois frottements ont faussé l’odométrie de 3 m en moyenne ; avec le SLAM : 3 cm.', 20, color=MUTED, align='c', anchor='m')
s.click(g)

s = new('zoom', 5)
s.header('Démonstration', 'Le mode jeu : un Snake dans l’entrepôt')
s.on_entry(picture(s.shapes, MEDIA / 'jeu.jpg', 72, 200, 720, 319.3, alt='Vue du jeu : point vert, murs rouges et piétons'), 'zoom', 0.2)
for i, (head, body, color) in enumerate((('Un point vert à atteindre', 'Il apparaît au hasard : +1 à chaque arrivée.', GREEN), ('Des murs et des piétons mobiles', 'Un nouvel obstacle tous les 3 points.', RED), ('Trois vies', 'Un contact en coûte une, puis la partie recommence.', YELLOW))):
    s.click(card(s, 820, 165 + 140 * i, 388, 125, head, body, border=color, title_color=color))
s.click(text(s.shapes, 72, 597, 1136, 28, 'Essai de 5 minutes : 7 points, 4 contacts, 1 fin de partie. Prochaine étape : prévoir les mouvements.', 19, color=MUTED, align='c'))

# ---------------------------------------------------------------- chapter 6
chapter(6, 'Résultats\net perspectives', RED, ['Mesures et indicateurs', 'Difficultés', 'Limites et conclusion'])

s = new('zoom', 6)
s.header('Résultats', 'Essai de 8 minutes de temps simulé')
for i, (x, value, unit, label, color) in enumerate(((72, '148', ' m', 'parcourus', CYAN), (362, '15', '', 'objets signalés', GREEN),
                                                    (652, '0', '', 'contact', YELLOW), (942, '2,3', ' cm', 'marge minimale', ORANGE))):
    g = s.group()
    box(g.shapes, x, 170, 266, 156)
    text(g.shapes, x, 184, 266, 90, [[(value, {}), (unit, {'size': 30})]], 70, color=color, bold=True, align='c')
    text(g.shapes, x, 280, 266, 26, label, 17, color=MUTED, align='c')
    s.on_entry(g, 'zoom', 0.25 + 0.15 * i)
question = text(s.shapes, 72, 374, 700, 28, 'Que sont les 15 objets signalés ?', 21, bold=True)
bar, x = s.group(), 72
for weight, label, color in ((4, '4 poteaux', CYAN), (4, '4 piles', GREEN), (3, '3 fûts', YELLOW), (4, '4 bouts de rayonnage', ORANGE)):
    w = 1136 * weight / 15
    b = box(bar.shapes, x, 420, w - 3, 58, fill=color, line=None, radius=0)
    fill_text(b.text_frame, label, 20, color=BG, bold=True, align='c', anchor='m')
    x += w
s.click((question, 'fade'), (bar, 'wipe'))
s.click(card(s, 72, 515, 556, 108, 'Tous fixes et réels', 'Chaque position est à moins de 0,2 m d’un élément fixe. Aucun ouvrier.', border=GREEN))
s.click(card(s, 652, 515, 556, 108, 'Limite observée', 'Vu de face, un bout de rayonnage ressemble à une caisse isolée.', border=ORANGE))

s = new('push', 6)
s.header('Résultats', 'Indicateurs de bon fonctionnement')
ROWS = [('Indicateur', 'Mesure', 'Référence', 'État'),
        ('LiDAR  /lidar/scan', '10,0 Hz', 'attendu : 10 Hz', 'OK'),
        ('Odométrie  /odom', '27,8 Hz', 'attendu : 30 Hz', 'OK'),
        ('Commandes  /cmd_vel', '10,0 Hz', 'une par balayage', 'OK'),
        ('Nœud object_seeker', '6 atteints', 'détecte et rejoint', 'OK'),
        ('Dérive finale de l’odométrie', '0 cm', 'limite : 20 cm', 'OK'),
        ('Contacts du châssis', '0', 'distance min. 4 cm', 'OK'),
        ('Ouvriers et chariot mobiles', '3 sur 3', 'nœud traffic', 'OK')]
frame = s.shapes.add_table(len(ROWS), 4, E(140), E(150), E(1000), E(464))
table = frame.table
tbl = frame._element.graphic.graphicData.tbl
tbl.tblPr.find(qn('a:tableStyleId')).text = '{2D5ABB26-0587-4C30-8999-92F81FD0307C}'   # "No Style, No Grid"
for k, w in enumerate((420, 180, 290, 110)):
    table.columns[k].width = E(w)
for i, row in enumerate(ROWS):
    table.rows[i].height = E(58)
    for k, value in enumerate(row):
        cell = table.cell(i, k)
        cell.fill.solid()
        paint(cell.fill.fore_color, '1C3A5C' if i == 0 else (PANEL if i % 2 else '18253F'))
        cell.margin_left = cell.margin_right = E(18)
        fill_text(cell.text_frame, value, 19 if i else 17,
                  color=(CYAN if i == 0 else GREEN if k == 3 else MUTED if k == 2 else INK),
                  bold=i == 0 or k in (1, 3), align='r' if k == 1 else ('c' if k == 3 else 'l'), anchor='m')
        cell.text_frame._txBody.find(qn('a:bodyPr')).clear()
        cell.vertical_anchor = MSO_ANCHOR.MIDDLE
s.on_entry(frame, 'fade', 0.3)
s.on_entry(text(s.shapes, 0, 630, 1280, 22, 'Mesures d’un essai enregistré de 170 s', 16, color=MUTED, align='c'), 'fade', 0.8)

s = new('push', 6)
s.header('Résultats', 'Le SLAM corrige la position')
for x, head, value, detail, color, side, delay in (
        (72, 'Odométrie seule', '27', 'd’erreur moyenne · 70 cm au maximum', ORANGE, 'left', .25),
        (652, 'Avec SLAM', '2', 'd’erreur moyenne · 6,5 cm au maximum', GREEN, 'right', .45)):
    g = s.group()
    box(g.shapes, x, 170, 556, 250)
    text(g.shapes, x, 192, 556, 30, head, 21, color=MUTED, align='c')
    text(g.shapes, x, 228, 556, 126, [[(value, {}), (' cm', {'size': 38})]], 96, color=color, bold=True, align='c')
    text(g.shapes, x, 366, 556, 28, detail, 18, color=MUTED, align='c')
    s.on_entry(g, side, delay)
s.click(card(s, 72, 450, 556, 120, 'Comment ?', 'Position comparée à celle du simulateur : 70 m parcourus en 270 s.'))
s.click(card(s, 652, 450, 556, 120, 'Pourquoi ?', 'Les glissements des roues s’accumulent ; la carte, elle, ne bouge pas.'))

s = new('wipe', 6)
s.header('Retour d’expérience', 'Difficultés et solutions')
for x, y, head, body, fix in (
        (72, 170, 'Le robot se perdait', 'Odométrie fausse de 3,7 m : les roues cylindriques touchaient le sol sur toute leur largeur.',
         '→ Contact sphérique, puis correction par SLAM.'),
        (652, 170, 'Un choc avec le chariot élévateur', 'Ses fourches passaient au-dessus du plan du LiDAR.',
         '→ Fourches placées à la hauteur du balayage.'),
        (72, 405, 'Des ouvriers « objets »', 'Immobiles devant le robot, ils semblaient fixes.',
         '→ Décision à plus de 1,6 m et mémorisation du mouvement.'),
        (652, 405, 'Des mesures incohérentes', 'Une ancienne simulation tournait encore et publiait sur les mêmes topics.',
         '→ Vérifier et arrêter les processus restants.')):
    g = s.group()
    box(g.shapes, x, y, 556, 210)
    text(g.shapes, x + 22, y + 20, 512, 28, head, 22, color=RED, bold=True)
    text(g.shapes, x + 22, y + 62, 512, 60, body, 18, color=MUTED, spacing=1.1)
    text(g.shapes, x + 22, y + 140, 512, 52, fix, 18, color=GREEN)
    s.click(g)

s = new('push', 6)
s.header('Bilan', 'Limites et perspectives')
panels = []
for x, head, color, side, delay in ((72, 'Limites', ORANGE, 'left', .25), (652, 'Perspectives', GREEN, 'right', .4)):
    g = s.group()
    box(g.shapes, x, 170, 556, 450)
    text(g.shapes, x + 22, 192, 500, 34, head, 26, color=color, bold=True)
    s.on_entry(g, side, delay)
for x, items in ((72, ('Obstacles sous 24 cm invisibles.', 'Un bout de rayonnage peut passer pour un objet.',
                       'La carte enregistrée n’est pas encore rechargée.', 'Validé en simulation, pas sur un robot réel.')),
                 (652, ('Prévoir le mouvement des obstacles.', 'Planifier sur la carte avec Nav2.',
                        'Ajouter une caméra pour reconnaître les objets.', 'Porter le programme C sur un robot réel.'))):
    for i, item in enumerate(items):
        g = s.group()
        box(g.shapes, x + 26, 262 + 62 * i, 10, 10, fill=CYAN, line=None, radius=3)
        text(g.shapes, x + 52, 252 + 62 * i, 480, 54, item, 20)
        s.click(g)

s = new('fade', 6)
s.header('Conclusion', 'Ce qu’il faut retenir')
for i, para in enumerate((
        [('Une chaîne complète : ', {}), ('monde, robot, communication et décision', {'bold': True}), ('.', {})],
        [('En ', {}), ('C', {'bold': True}), (' et avec un seul LiDAR : ', {}), ('chercher, éviter, explorer', {'bold': True}), ('.', {})],
        [('Mesuré', {'bold': True}), (' : 148 m sans contact en recherche, 2 cm d’erreur avec SLAM.', {})])):
    g = s.group()
    num(g.shapes, 120, 185 + 90 * i, i + 1)
    text(g.shapes, 190, 185 + 90 * i, 1010, 42, [para], 27, anchor='m')
    s.click(g)
g = s.group()
box(g.shapes, 120, 490, 1040, 112, line=BLUE, width=1.5)
text(g.shapes, 120, 508, 1040, 24, 'Code source', 17, color=MUTED, align='c')
link = text(g.shapes, 120, 544, 1040, 34, 'github.com/mressid/lidar-warehouse-robot', 25, color=CYAN, bold=True, align='c')
link.text_frame.paragraphs[0].runs[0].hyperlink.address = 'https://github.com/mressid/lidar-warehouse-robot'
s.click(g)

# ---------------------------------------------------------------- questions
s = new('zoom', 0)
solid_background(s)
picture(s.shapes, radar_gif(640, 360, 320, 172, 310, .55, False), 0, 0, 1280, 720, rounded=0, alt='Balayage radar')
s.on_entry(s.title('Questions ?', 140, 250, 1000, 130, 100, align='c', anchor='m'), 'zoom', 0.3)
s.on_entry(text(s.shapes, 0, 410, 1280, 30, 'Amine Essid · Bachir Trabelsi · Majdi Dridi', 22, color=MUTED, align='c'), 'up', 0.7)

# ---------------------------------------------------------------- footers, animations, sections
total = len(slides)
for number, s in enumerate(slides, 1):
    is_chapter = s.s.slide_layout.name == 'Section Header'
    if 1 < number < total and not is_chapter:
        s.footer(number, total)
    write_timing(s)

names = ['Ouverture', 'Contexte', 'Problématique et objectifs', 'Technologies', 'Conception et algorithmes',
         'Réalisation et démonstration', 'Résultats et perspectives', 'Questions']
members = {name: [] for name in names}
for number, (s, sld) in enumerate(zip(slides, prs.slides._sldIdLst), 1):
    key = 'Questions' if number == total else names[s.section]
    members[key].append(sld.get('id'))
P14 = 'http://schemas.microsoft.com/office/powerpoint/2010/main'
sections = ''.join(
    f'<p14:section name="{name}" id="{{{str(uuid.uuid5(uuid.NAMESPACE_URL, name)).upper()}}}"><p14:sldIdLst>'
    + ''.join(f'<p14:sldId id="{i}"/>' for i in members[name]) + '</p14:sldIdLst></p14:section>'
    for name in names)
ext = etree.fromstring(f'<p:extLst {NS}><p:ext uri="{{521415D9-36F7-43E2-AB2F-B90AF26B5E84}}">'
                       f'<p14:sectionLst xmlns:p14="{P14}">{sections}</p14:sectionLst></p:ext></p:extLst>')
root = prs.part._element
if root.find(qn('p:extLst')) is not None:
    root.remove(root.find(qn('p:extLst')))
root.append(ext)

prs.core_properties.title = 'Robot mobile autonome : détection d’objets par LiDAR et évitement d’obstacles'
prs.core_properties.author = 'Amine Essid, Bachir Trabelsi, Majdi Dridi'
prs.core_properties.last_modified_by = 'Amine Essid'
prs.core_properties.comments = ''
out = ROOT / 'presentation.pptx'
prs.save(out)
print(f'{out.name}: {total} slides, {sum(len(s.clicks) for s in slides)} clicks, {out.stat().st_size / 1e6:.1f} MB')
