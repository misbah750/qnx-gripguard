#!/usr/bin/env python3
"""Build Word (.docx) and PDF versions of the GripGuard Markdown documents.

Usage:
    python scripts/build_docs.py                      # all docs/submission/*.md
    python scripts/build_docs.py path/to/file.md ...

Requires: python-docx, reportlab, matplotlib (equations are rendered as images).
The Markdown subset supported is the one the GripGuard documents use: headings,
paragraphs, bullet and numbered lists, pipe tables, fenced code, display maths
between \\[ and \\], and inline **bold**, *italic*, `code` and \\( maths \\).
"""
import argparse
import glob
import hashlib
import os
import re
import sys
import tempfile

HEADER_TEXT = "QNX GRIPGUARD | ENGINEERING DOCUMENTATION"
FOOTER_TEXT = "Team working document"
AUTHOR = "QNX GripGuard Team"
NAVY = "17365D"
SHADE = "F2F6FA"
GRID = "C9D3DE"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ----------------------------------------------------------------- parsing --

TABLE_SEP = re.compile(r"^\|[\s:|-]+\|$")


def parse(md):
    lines = md.replace("\r\n", "\n").split("\n")
    blocks, para = [], []
    seen_title = False

    def flush():
        nonlocal para
        if para:
            blocks.append(("para", para))
            para = []

    i = 0
    while i < len(lines):
        raw = lines[i]
        s = raw.strip()
        if not s:
            flush()
            i += 1
            continue
        if s.startswith("```"):
            flush()
            j, buf = i + 1, []
            while j < len(lines) and not lines[j].strip().startswith("```"):
                buf.append(lines[j])
                j += 1
            blocks.append(("code", "\n".join(buf)))
            i = j + 1
            continue
        if s == r"\[":
            flush()
            j, buf = i + 1, []
            while j < len(lines) and lines[j].strip() != r"\]":
                buf.append(lines[j].strip())
                j += 1
            blocks.append(("math", " ".join(buf)))
            i = j + 1
            continue
        m = re.match(r"^(#{1,6})\s+(.*)$", s)
        if m:
            flush()
            level, text = len(m.group(1)), m.group(2).strip()
            if level == 1 and not seen_title:
                blocks.append(("title", text))
                seen_title = True
            elif level == 2 and blocks and blocks[-1][0] == "title":
                blocks.append(("subtitle", text))
            else:
                blocks.append(("h%d" % min(level - 1, 3), text))
            i += 1
            continue
        if s.startswith("|"):
            flush()
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                row = lines[i].strip()
                if not TABLE_SEP.match(row):
                    cells = [c.strip() for c in row.strip("|").split("|")]
                    rows.append(cells)
                i += 1
            blocks.append(("table", rows))
            continue
        if re.match(r"^[-*]\s+", s):
            flush()
            items = []
            while i < len(lines) and re.match(r"^\s*[-*]\s+", lines[i]):
                items.append(re.sub(r"^\s*[-*]\s+", "", lines[i]).strip())
                i += 1
            blocks.append(("bullets", items))
            continue
        if re.match(r"^\d+\.\s+", s):
            flush()
            items = []
            while i < len(lines) and re.match(r"^\s*\d+\.\s+", lines[i]):
                mm = re.match(r"^\s*(\d+)\.\s+(.*)$", lines[i])
                items.append((mm.group(1), mm.group(2).strip()))
                i += 1
            blocks.append(("numbers", items))
            continue
        para.append(raw.rstrip("\n"))
        i += 1
    flush()
    return blocks


TEX_MAP = [
    (r"\hat{\mu}", "μ\u0302"), (r"\mu", "μ"), (r"\eta", "η"), (r"\kappa", "κ"),
    (r"\delta", "δ"), (r"\rho", "ρ"), (r"\leq", "≤"), (r"\geq", "≥"),
    (r"\sqrt", "√"), (r"\,", " "), (r"\Delta", "Δ"), (r"\cdot", "·"),
]


def tex_inline(tex):
    out = tex
    for a, b in TEX_MAP:
        out = out.replace(a, b)
    out = out.replace("^2", "²").replace("{", "").replace("}", "").replace("\\", "")
    return out


INLINE = re.compile(r"(`[^`]+`|\*\*[^*]+\*\*|\\\(.+?\\\)|\*[^*\s][^*]*\*)")


def runs(text):
    """Split inline Markdown into (text, bold, italic, code) runs."""
    out = []
    for tok in INLINE.split(text):
        if not tok:
            continue
        if tok.startswith("`") and tok.endswith("`"):
            out.append((tok[1:-1], False, False, True))
        elif tok.startswith("**") and tok.endswith("**"):
            out.append((tok[2:-2], True, False, False))
        elif tok.startswith("\\(") and tok.endswith("\\)"):
            out.append((tex_inline(tok[2:-2]), False, True, False))
        elif tok.startswith("*") and tok.endswith("*") and len(tok) > 2:
            out.append((tok[1:-1], False, True, False))
        else:
            out.append((tok, False, False, False))
    return out


def para_lines(lines):
    """Join paragraph lines; a line ending in two spaces forces a line break."""
    segs, cur = [], []
    for ln in lines:
        hard = ln.endswith("  ")
        cur.append(ln.strip())
        if hard:
            segs.append(" ".join(cur))
            cur = []
    if cur:
        segs.append(" ".join(cur))
    return segs


# ----------------------------------------------------------------- maths ---

_math_dir = tempfile.mkdtemp(prefix="gg_math_")


def render_math(tex):
    """Render display maths to PNG; returns (path, width_in, height_in) or None."""
    import matplotlib
    matplotlib.use("Agg")
    matplotlib.rcParams["mathtext.fontset"] = "cm"
    from matplotlib import mathtext
    from matplotlib.font_manager import FontProperties
    from PIL import Image

    dpi = 250
    name = hashlib.sha1(tex.encode("utf-8")).hexdigest()[:16] + ".png"
    path = os.path.join(_math_dir, name)
    if not os.path.exists(path):
        try:
            # display style: full-size fractions, as LaTeX does in \[ ... \]
            shown = tex.replace(r"\frac", r"\dfrac")
            mathtext.math_to_image("$" + shown + "$", path, prop=FontProperties(size=12),
                                   dpi=dpi, format="png")
        except Exception as exc:  # unsupported construct: fall back to text
            print("  warning: could not render maths %r: %s" % (tex[:60], exc))
            return None
    w, h = Image.open(path).size
    return path, w / dpi, h / dpi


# ------------------------------------------------------------------ DOCX ---

def build_docx(blocks, out_path, title):
    from docx import Document
    from docx.enum.text import WD_ALIGN_PARAGRAPH
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.shared import Inches, Pt, RGBColor

    navy = RGBColor.from_string(NAVY)
    doc = Document()
    sec = doc.sections[0]
    sec.page_width, sec.page_height = Inches(8.5), Inches(11)
    sec.top_margin = sec.bottom_margin = Inches(0.7)
    sec.left_margin = sec.right_margin = Inches(0.75)
    text_width = 8.5 - 1.5

    normal = doc.styles["Normal"]
    normal.font.name = "Calibri"
    normal.font.size = Pt(10.5)
    normal.element.rPr.rFonts.set(qn("w:eastAsia"), "Calibri")
    for sname, size in (("Heading 1", 15), ("Heading 2", 12.5), ("Heading 3", 11)):
        st = doc.styles[sname]
        st.font.name = "Calibri"
        st.font.size = Pt(size)
        st.font.bold = True
        st.font.color.rgb = navy

    def shade(pr, fill):
        shd = OxmlElement("w:shd")
        shd.set(qn("w:val"), "clear")
        shd.set(qn("w:color"), "auto")
        shd.set(qn("w:fill"), fill)
        pr.append(shd)

    def add_runs(p, text, size=None, color=None, bold_all=False):
        for t, b, it, code in runs(text):
            r = p.add_run(t)
            r.bold = b or bold_all
            r.italic = it
            if code:
                r.font.name = "Consolas"
                r._element.rPr.rFonts.set(qn("w:eastAsia"), "Consolas")
            if size:
                r.font.size = Pt(size)
            if color:
                r.font.color.rgb = color

    # header and footer
    hp = sec.header.paragraphs[0]
    hr = hp.add_run(HEADER_TEXT)
    hr.font.size = Pt(8)
    hr.font.color.rgb = RGBColor.from_string("6B7B8C")
    fp = sec.footer.paragraphs[0]
    fp.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fr = fp.add_run(FOOTER_TEXT + " \u2022 Page ")
    fr.font.size = Pt(8)
    run = fp.add_run()
    run.font.size = Pt(8)
    for tag, val in (("begin", None), ("instr", "PAGE"), ("end", None)):
        if tag == "instr":
            el = OxmlElement("w:instrText")
            el.set(qn("xml:space"), "preserve")
            el.text = val
        else:
            el = OxmlElement("w:fldChar")
            el.set(qn("w:fldCharType"), tag)
        run._r.append(el)

    for kind, data in blocks:
        if kind == "title":
            p = doc.add_paragraph()
            add_runs(p, data, size=26, color=navy, bold_all=True)
        elif kind == "subtitle":
            p = doc.add_paragraph()
            add_runs(p, data, size=14, color=navy)
        elif kind in ("h1", "h2", "h3"):
            p = doc.add_paragraph(style={"h1": "Heading 1", "h2": "Heading 2", "h3": "Heading 3"}[kind])
            add_runs(p, data)
        elif kind == "para":
            p = doc.add_paragraph()
            for k, seg in enumerate(para_lines(data)):
                if k:
                    p.add_run().add_break()
                add_runs(p, seg)
        elif kind == "bullets":
            for item in data:
                add_runs(doc.add_paragraph(style="List Bullet"), item)
        elif kind == "numbers":
            for num, item in data:
                p = doc.add_paragraph()
                p.paragraph_format.left_indent = Inches(0.3)
                p.paragraph_format.first_line_indent = Inches(-0.25)
                p.paragraph_format.space_after = Pt(2)
                p.add_run(num + ".\t")
                add_runs(p, item)
        elif kind == "table":
            ncols = max(len(r) for r in data)
            table = doc.add_table(rows=len(data), cols=ncols)
            table.style = "Table Grid"
            for ri, row in enumerate(data):
                for ci in range(ncols):
                    cell = table.cell(ri, ci)
                    cell.text = ""
                    p = cell.paragraphs[0]
                    text = row[ci] if ci < len(row) else ""
                    if ri == 0:
                        add_runs(p, text, size=8, color=RGBColor(255, 255, 255), bold_all=True)
                        shade(cell._tc.get_or_add_tcPr(), NAVY)
                    else:
                        add_runs(p, text, size=8)
                        if ri % 2 == 0:
                            shade(cell._tc.get_or_add_tcPr(), SHADE)
            doc.add_paragraph()
        elif kind == "code":
            p = doc.add_paragraph()
            shade(p._p.get_or_add_pPr(), SHADE)
            for k, ln in enumerate(data.split("\n")):
                if k:
                    p.add_run().add_break()
                r = p.add_run(ln)
                r.font.name = "Consolas"
                r.font.size = Pt(8)
        elif kind == "math":
            img = render_math(data)
            if img:
                path, w, _ = img
                p = doc.add_paragraph()
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER
                p.add_run().add_picture(path, width=Inches(min(w, text_width)))
            else:
                p = doc.add_paragraph()
                r = p.add_run(data)
                r.font.name = "Consolas"

    cp = doc.core_properties
    cp.title = title
    cp.author = AUTHOR
    cp.comments = "Built from Markdown by scripts/build_docs.py"
    doc.save(out_path)


# ------------------------------------------------------------------- PDF ---

def register_fonts():
    from reportlab.lib.fonts import addMapping
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont

    candidates = [
        ("C:/Windows/Fonts", "calibri.ttf", "calibrib.ttf", "calibrii.ttf", "calibriz.ttf", "consola.ttf"),
        ("/usr/share/fonts/truetype/dejavu", "DejaVuSans.ttf", "DejaVuSans-Bold.ttf",
         "DejaVuSans-Oblique.ttf", "DejaVuSans-BoldOblique.ttf", "DejaVuSansMono.ttf"),
    ]
    for d, n, b, i, bi, mono in candidates:
        paths = [os.path.join(d, f) for f in (n, b, i, bi, mono)]
        if all(os.path.exists(p) for p in paths):
            for name, p in zip(("Body", "Body-B", "Body-I", "Body-BI", "Mono"), paths):
                pdfmetrics.registerFont(TTFont(name, p))
            addMapping("Body", 0, 0, "Body")
            addMapping("Body", 1, 0, "Body-B")
            addMapping("Body", 0, 1, "Body-I")
            addMapping("Body", 1, 1, "Body-BI")
            return "Body", "Mono"
    print("  warning: no Unicode TTF font found; Greek letters may not display")
    return "Helvetica", "Courier"


def build_pdf(blocks, out_path, title):
    from reportlab.lib import colors
    from reportlab.lib.enums import TA_CENTER
    from reportlab.lib.pagesizes import letter
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import inch
    from reportlab.platypus import (Image, Paragraph, Preformatted, SimpleDocTemplate,
                                    Spacer, Table, TableStyle)
    from xml.sax.saxutils import escape

    body, mono = register_fonts()
    navy = colors.HexColor("#" + NAVY)
    shade = colors.HexColor("#" + SHADE)
    grid = colors.HexColor("#" + GRID)

    base = ParagraphStyle("base", fontName=body, fontSize=10, leading=13.2, spaceAfter=5)
    st = {
        "title": ParagraphStyle("title", parent=base, fontSize=24, leading=28, textColor=navy, spaceAfter=4),
        "subtitle": ParagraphStyle("subtitle", parent=base, fontSize=13.5, leading=17, textColor=navy, spaceAfter=10),
        "h1": ParagraphStyle("h1", parent=base, fontSize=14.5, leading=18, textColor=navy, spaceBefore=12,
                             spaceAfter=5, keepWithNext=1),
        "h2": ParagraphStyle("h2", parent=base, fontSize=12, leading=15, textColor=navy, spaceBefore=8,
                             spaceAfter=4, keepWithNext=1),
        "h3": ParagraphStyle("h3", parent=base, fontSize=10.5, leading=13.5, textColor=navy, spaceBefore=6,
                             spaceAfter=3, keepWithNext=1),
        "para": base,
        "bullet": ParagraphStyle("bullet", parent=base, leftIndent=16, bulletIndent=4, spaceAfter=2.5),
        "number": ParagraphStyle("number", parent=base, leftIndent=18, bulletIndent=2, spaceAfter=2.5),
        "cell": ParagraphStyle("cell", parent=base, fontSize=8, leading=10, spaceAfter=0),
        "cellh": ParagraphStyle("cellh", parent=base, fontSize=8, leading=10, spaceAfter=0,
                                textColor=colors.white),
        "code": ParagraphStyle("code", fontName=mono, fontSize=7.5, leading=9.5),
    }

    def markup(text, bold_all=False):
        parts = []
        for t, b, it, code in runs(text):
            t = escape(t)
            if code:
                t = '<font face="%s">%s</font>' % (mono, t)
            if it:
                t = "<i>%s</i>" % t
            if b or bold_all:
                t = "<b>%s</b>" % t
            parts.append(t)
        return "".join(parts)

    width = letter[0] - 1.5 * inch
    story = []
    for kind, data in blocks:
        if kind in ("title", "subtitle", "h1", "h2", "h3"):
            story.append(Paragraph(markup(data, bold_all=kind != "subtitle"), st[kind]))
        elif kind == "para":
            story.append(Paragraph("<br/>".join(markup(s) for s in para_lines(data)), st["para"]))
        elif kind == "bullets":
            for item in data:
                story.append(Paragraph(markup(item), st["bullet"], bulletText="\u2022"))
            story.append(Spacer(1, 3))
        elif kind == "numbers":
            for num, item in data:
                story.append(Paragraph(markup(item), st["number"], bulletText=num + "."))
            story.append(Spacer(1, 3))
        elif kind == "table":
            ncols = max(len(r) for r in data)
            rows = []
            for ri, row in enumerate(data):
                cells = [row[c] if c < len(row) else "" for c in range(ncols)]
                rows.append([Paragraph(markup(c, bold_all=ri == 0), st["cellh" if ri == 0 else "cell"])
                             for c in cells])
            weights = []
            for c in range(ncols):
                longest = max(len(r[c]) if c < len(r) else 0 for r in data)
                weights.append(min(max(longest, 6), 60))
            total = float(sum(weights))
            col_w = [width * w / total for w in weights]
            t = Table(rows, colWidths=col_w, repeatRows=1)
            style = [
                ("BACKGROUND", (0, 0), (-1, 0), navy),
                ("GRID", (0, 0), (-1, -1), 0.4, grid),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("TOPPADDING", (0, 0), (-1, -1), 3),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
            ]
            for ri in range(2, len(rows), 2):
                style.append(("BACKGROUND", (0, ri), (-1, ri), shade))
            t.setStyle(TableStyle(style))
            story.extend([t, Spacer(1, 8)])
        elif kind == "code":
            pre = Preformatted(data, st["code"])
            box = Table([[pre]], colWidths=[width])
            box.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), shade),
                                     ("BOX", (0, 0), (-1, -1), 0.4, grid),
                                     ("LEFTPADDING", (0, 0), (-1, -1), 6)]))
            story.extend([box, Spacer(1, 6)])
        elif kind == "math":
            img = render_math(data)
            if img:
                path, w, h = img
                scale = min(1.0, (width / inch) / w)
                im = Image(path, width=w * inch * scale, height=h * inch * scale)
                im.hAlign = "CENTER"
                story.extend([Spacer(1, 2), im, Spacer(1, 6)])
            else:
                story.append(Paragraph(escape(data), st["code"]))

    def on_page(canvas, doc):
        canvas.saveState()
        canvas.setFont(body, 7.5)
        canvas.setFillColor(colors.HexColor("#6B7B8C"))
        canvas.drawString(0.75 * inch, letter[1] - 0.45 * inch, HEADER_TEXT)
        canvas.drawCentredString(letter[0] / 2, 0.4 * inch, "%s \u2022 Page %d" % (FOOTER_TEXT, doc.page))
        canvas.restoreState()

    doc = SimpleDocTemplate(out_path, pagesize=letter, leftMargin=0.75 * inch, rightMargin=0.75 * inch,
                            topMargin=0.7 * inch, bottomMargin=0.7 * inch, title=title, author=AUTHOR)
    doc.build(story, onFirstPage=on_page, onLaterPages=on_page)


# ------------------------------------------------------------------- main ---

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("files", nargs="*", help="Markdown files (default: docs/submission/*.md)")
    args = ap.parse_args()
    files = args.files or sorted(glob.glob(os.path.join(ROOT, "docs", "submission", "*.md")))
    if not files:
        sys.exit("no Markdown files found")
    for md_path in files:
        with open(md_path, encoding="utf-8") as f:
            blocks = parse(f.read())
        title = next((d for k, d in blocks if k == "title"), os.path.basename(md_path))
        sub = next((d for k, d in blocks if k == "subtitle"), "")
        full_title = (title + " - " + sub) if sub else title
        stem = os.path.splitext(md_path)[0]
        build_docx(blocks, stem + ".docx", full_title)
        build_pdf(blocks, stem + ".pdf", full_title)
        print("built %s.docx and %s.pdf (%d blocks)" % (os.path.basename(stem), os.path.basename(stem), len(blocks)))


if __name__ == "__main__":
    main()
