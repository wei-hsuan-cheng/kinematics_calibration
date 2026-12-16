"""Slide building blocks (python-pptx): the style shared with the dynamics identification's reports."""

from __future__ import annotations

import math
import re
from pathlib import Path

from lxml import etree
from PIL import Image
from pptx import Presentation
from pptx.chart.data import CategoryChartData
from pptx.dml.color import RGBColor
from pptx.enum.chart import XL_CHART_TYPE, XL_LABEL_POSITION, XL_LEGEND_POSITION
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

DOCS = Path(__file__).resolve().parents[1] / "docs" / "figures"
EQ = DOCS / "equations"
INK, MUTED, ID, DARK = "1A1A1A", "5A5955", "0B3A9E", "0F1E3D"
GREEN, ORANGE, AMBER, GRAY, CARD, LINE = "1BAF7A", "EB6834", "EDA100", "8F8E89", "F1F4F9", "C9CED8"
HEAD, BODY = "Cambria", "Calibri"
W, H = 13.333, 7.5
EQ_SCALE = 1.45          # LaTeX at 12 pt, placed at 1.45x: math reads like 17 pt text


def rgb(h):
    return RGBColor.from_string(h)


SUB = re.compile(r"(?<=[A-Za-zρτκ])_([A-Za-z0-9±]+)")


def pieces(t, sub=True):
    """Split 'I_a and F_c' into [('I', False), ('a', True), ...]: x_y becomes x with subscript y; `names` stay as they are."""
    out = []
    for n, part in enumerate(t.split("`")):
        k = 0
        for m in SUB.finditer(part) if sub and n % 2 == 0 else ():
            out += [(part[k:m.start()], False), (m.group(1), True)]
            k = m.end()
        out.append((part[k:], False))
    return [(a, b) for a, b in out if a]


def add_runs(p, t, ro=None, sub=True):
    ro = ro or {}
    runs = []
    for piece, is_sub in pieces(t, sub):
        r = p.add_run()
        r.text = piece
        if is_sub:
            r.font._rPr.set("baseline", "-25000")
        if "color" in ro:
            r.font.color.rgb = rgb(ro["color"])
        if "bold" in ro:
            r.font.bold = ro["bold"]
        if ro.get("italic"):
            r.font.italic = True
        runs.append(r)
    return runs


# ----------------------------------------------------------------------------- deck helpers

def set_theme_fonts(prs):
    master = prs.slide_master
    for rel in master.part.rels.values():
        if rel.reltype.endswith("/theme"):
            part = rel.target_part
            root = etree.fromstring(part.blob)
            a = "{http://schemas.openxmlformats.org/drawingml/2006/main}"
            root.find(f".//{a}majorFont/{a}latin").set("typeface", HEAD)
            root.find(f".//{a}minorFont/{a}latin").set("typeface", BODY)
            part._blob = etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True)


def place_layouts(prs):
    """Move the template's title placeholders to the 16:9 canvas."""
    for layout in prs.slide_layouts:
        for ph in layout.placeholders:
            t = ph.placeholder_format.type
            if t is not None and "TITLE" in str(t) and "SUB" not in str(t) and "CENTER" not in str(t):
                ph.left, ph.top, ph.width, ph.height = Inches(0.6), Inches(0.35), Inches(W - 1.2), Inches(0.9)


def para_fmt(p, size, color=INK, bold=False, italic=False, font=None, align=None, space_after=None, bullet=False, level=0):
    if align is not None:
        p.alignment = align
    if space_after is not None:
        p.space_after = Pt(space_after)
    p.level = level
    pPr = p._p.get_or_add_pPr()
    if bullet:
        pPr.set("marL", str(int(Inches(0.28 + 0.28 * level))))
        pPr.set("indent", str(int(-Inches(0.22))))
        for tag in ("a:buNone", "a:buChar", "a:buAutoNum"):
            for el in pPr.findall(qn(tag)):
                pPr.remove(el)
        bu = etree.SubElement(pPr, qn("a:buChar"))
        bu.set("char", "•" if level == 0 else "–")
    else:
        etree.SubElement(pPr, qn("a:buNone"))
    for r in p.runs:
        f = r.font
        f.size = Pt(size)
        f.bold = bold if f.bold is None else f.bold
        f.italic = italic
        if font:
            f.name = font
        if f.color.type is None:
            f.color.rgb = rgb(color)


def text(slide, x, y, w, h, paras, size=16, color=INK, bold=False, font=None, align=None, anchor=MSO_ANCHOR.TOP,
         space_after=6, name=None, margin=0.0, sub=True):
    """paras: str | list of str | list of (runs, opts); runs = str or [(text, {color,bold,italic})]."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if name:
        tb.name = name
    tf = tb.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    for side in ("left", "right", "top", "bottom"):
        setattr(tf, f"margin_{side}", Inches(margin))
    if isinstance(paras, str):
        paras = [paras]
    for i, item in enumerate(paras):
        runs, opts = (item, {}) if not isinstance(item, tuple) else item
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        if isinstance(runs, str):
            runs = [(runs, {})]
        for t, ro in runs:
            add_runs(p, t, ro, sub)
        para_fmt(p, opts.get("size", size), opts.get("color", color), opts.get("bold", bold), font=font,
                 align=opts.get("align", align), space_after=opts.get("space_after", space_after),
                 bullet=opts.get("bullet", False), level=opts.get("level", 0))
    return tb


def bullets(items, size=16, **kw):
    out = []
    for it in items:
        level = 0
        if isinstance(it, tuple) and isinstance(it[0], int):
            level, it = it
        out.append((it, dict(bullet=True, level=level, size=size - 1 * level, **kw)))
    return out


def card(slide, x, y, w, h, fill=CARD, name=None):
    s = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    s.adjustments[0] = 0.06
    s.fill.solid()
    s.fill.fore_color.rgb = rgb(fill)
    s.line.fill.background()
    s.shadow.inherit = False
    if name:
        s.name = name
    return s


def picture(slide, path, x, y, w=None, h=None, name=None, alt=None):
    """Fit into the box (w, h) keeping the aspect ratio; centered in the box."""
    iw, ih = Image.open(path).size
    if w and h:
        s = min(w / iw, h / ih)
        pw, phh = iw * s, ih * s
        x, y = x + (w - pw) / 2, y + (h - phh) / 2
    elif w:
        pw, phh = w, w * ih / iw
    else:
        pw, phh = h * iw / ih, h
    pic = slide.shapes.add_picture(str(path), Inches(x), Inches(y), Inches(pw), Inches(phh))
    if name:
        pic.name = name
    if alt:
        pic._element.nvPicPr.cNvPr.set("descr", alt)
    return pic


def equation(slide, key, x, y, w_max=None):
    """Place docs/figures/equations/<key>.png (12 pt LaTeX at 600 dpi, see render.sh there); return its lower edge."""
    png = EQ / f"{key}.png"
    w, h = (v / 600 * EQ_SCALE for v in Image.open(png).size)
    if w_max and w > w_max:
        h, w = h * w_max / w, w_max
    pic = slide.shapes.add_picture(str(png), Inches(x), Inches(y), Inches(w), Inches(h))
    pic.name = f"eq_{key}"
    pic._element.nvPicPr.cNvPr.set("descr", f"Equation ({key}); LaTeX source in docs/figures/equations/{key}.tex")
    return y + h


def table(slide, x, y, w, rows, col_w=None, size=13, header_fill=DARK, row_h=0.36, first_col_bold=True, highlight=None, sub=True):
    nr, nc = len(rows), len(rows[0])
    shape = slide.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(row_h * nr))
    tbl = shape.table
    tblPr = tbl._tbl.tblPr
    style = tblPr.find(qn("a:tableStyleId"))
    if style is None:
        style = etree.SubElement(tblPr, qn("a:tableStyleId"))
    style.text = "{5940675A-B579-460E-94D1-54222C63F5DA}"   # No Style, Table Grid
    if col_w:
        for i, cw in enumerate(col_w):
            tbl.columns[i].width = Inches(cw)
    for r in range(nr):
        tbl.rows[r].height = Inches(row_h)
        for c in range(nc):
            cell = tbl.cell(r, c)
            cell.margin_left = cell.margin_right = Inches(0.06)
            cell.margin_top = cell.margin_bottom = Inches(0.02)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            tf = cell.text_frame
            p = tf.paragraphs[0]
            p.alignment = PP_ALIGN.LEFT if c == 0 else PP_ALIGN.CENTER
            for run in add_runs(p, str(rows[r][c]), sub=sub):
                f = run.font
                f.size = Pt(size)
                f.name = BODY
                f.color.rgb = rgb("FFFFFF" if r == 0 else INK)
                f.bold = r == 0 or (c == 0 and first_col_bold) or (highlight is not None and r in highlight)
            cell.fill.solid()
            if r == 0:
                cell.fill.fore_color.rgb = rgb(header_fill)
            else:
                cell.fill.fore_color.rgb = rgb("FFFFFF" if r % 2 else "F5F6F8")
            for edge in ("a:lnL", "a:lnR", "a:lnT", "a:lnB"):
                tcPr = cell._tc.get_or_add_tcPr()
                ln = etree.SubElement(tcPr, qn(edge), w="6350")
                sf = etree.SubElement(ln, qn("a:solidFill"))
                etree.SubElement(sf, qn("a:srgbClr"), val=LINE)
    return y + row_h * nr


class Deck:
    def __init__(self, foot):
        self.foot = foot
        self.titles = []
        self.prs = Presentation()
        self.prs.slide_width, self.prs.slide_height = Inches(W), Inches(H)
        set_theme_fonts(self.prs)
        place_layouts(self.prs)
        self.n = 0

    def slide(self, title, notes="", dark=False, footer=True):
        layout = self.prs.slide_layouts[5]          # Title Only
        s = self.prs.slides.add_slide(layout)
        self.n += 1
        self.titles.append(title)
        if dark:
            s.background.fill.solid()
            s.background.fill.fore_color.rgb = rgb(DARK)
        t = s.shapes.title
        t.text = title
        tf = t.text_frame
        tf.word_wrap = True
        tf.vertical_anchor = MSO_ANCHOR.MIDDLE
        for side in ("left", "right"):
            setattr(tf, f"margin_{side}", 0)
        p = tf.paragraphs[0]
        p.alignment = PP_ALIGN.LEFT
        f = p.runs[0].font
        f.size, f.bold, f.name = Pt(30), True, HEAD
        f.color.rgb = rgb("FFFFFF" if dark else DARK)
        if footer:
            text(s, 0.6, H - 0.42, 9.0, 0.3, self.foot, size=10, color=GRAY, name="footer", sub=False)
            text(s, W - 1.6, H - 0.42, 1.0, 0.3, str(self.n), size=10, color=GRAY, align=PP_ALIGN.RIGHT, name="slide number")
        if notes:
            s.notes_slide.notes_text_frame.text = notes
        return s


def flow_box(slide, x, y, w, h, title, lines, fill, title_color="FFFFFF", body_color="FFFFFF", size=13):
    b = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    b.adjustments[0] = 0.08
    b.fill.solid()
    b.fill.fore_color.rgb = rgb(fill)
    b.line.fill.background()
    b.shadow.inherit = False
    tf = b.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.TOP
    for side in ("left", "right"):
        setattr(tf, f"margin_{side}", Inches(0.1))
    tf.margin_top = Inches(0.1)
    p = tf.paragraphs[0]
    add_runs(p, title)
    para_fmt(p, size + 3, title_color, bold=True, space_after=4)
    for ln in lines:
        p = tf.add_paragraph()
        add_runs(p, ln)
        para_fmt(p, size, body_color, space_after=2)
    return b


def arrow(slide, x0, y0, x1, y1, color=MUTED, width=2.0):
    c = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x0), Inches(y0), Inches(x1), Inches(y1))
    c.line.color.rgb = rgb(color)
    c.line.width = Pt(width)
    ln = c.line._get_or_add_ln()
    etree.SubElement(ln, qn("a:tailEnd"), type="triangle", w="med", len="med")
    return c


def column_chart(slide, x, y, w, h, categories, series, colors, title, label_series=None, name="chart"):
    cd = CategoryChartData()
    cd.categories = categories
    for lab, vals in series:
        cd.add_series(lab, [None if v is None else round(v, 2) for v in vals])
    gf = slide.shapes.add_chart(XL_CHART_TYPE.COLUMN_CLUSTERED, Inches(x), Inches(y), Inches(w), Inches(h), cd)
    gf.name = name
    ch = gf.chart
    ch.has_legend = True
    ch.legend.position = XL_LEGEND_POSITION.TOP
    ch.legend.include_in_layout = False
    ch.legend.font.size = Pt(12)
    ch.font.size = Pt(13)
    ch.font.name = BODY
    for ser, c in zip(ch.series, colors):
        ser.format.fill.solid()
        ser.format.fill.fore_color.rgb = rgb(c)
    plot = ch.plots[0]
    plot.gap_width, plot.overlap = 60, -5
    if label_series is not None:
        sm = ch.series[label_series]
        sm.data_labels.show_value = True
        sm.data_labels.position = XL_LABEL_POSITION.OUTSIDE_END
        sm.data_labels.font.size = Pt(12)
        sm.data_labels.font.bold = True
        sm.data_labels.number_format = "0.00"
        sm.data_labels.number_format_is_linked = False
    va = ch.value_axis
    top = max(v for _, vals in series for v in vals if v is not None) or 1.0
    unit = next(u * 10.0 ** e for e in range(-3, 6) for u in (1, 2, 5) if top <= 8 * u * 10.0 ** e)
    va.maximum_scale, va.minimum_scale, va.major_unit = unit * math.ceil(1.05 * top / unit), 0, unit
    va.has_title = True
    va.axis_title.text_frame.text = title
    va.axis_title.text_frame.paragraphs[0].runs[0].font.size = Pt(13)
    va.major_gridlines.format.line.color.rgb = rgb("E4E3DF")
    va.format.line.fill.background()
    va.tick_labels.font.color.rgb = rgb(MUTED)
    ch.category_axis.tick_labels.font.color.rgb = rgb(MUTED)
    ch.category_axis.format.line.color.rgb = rgb(LINE)
    return gf


def b(head, tail=""):
    """One paragraph: bold head, plain tail."""
    return [(head + (" " if tail else ""), {"bold": True}), (tail, {})]
