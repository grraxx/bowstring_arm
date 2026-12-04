"""Build the Word report: report/bowstring_arm_report.docx from report/report.md.

1. A reference document (styles) made from pandoc's default: Harding Text Web for the text
   (the family name as installed: "Harding Text Web Regular"; the font is not embedded, its
   licence is web-only), Nature-like headings, captions, tables with rules only, A4, body 10 pt
   at 1.15 line spacing, page numbers in the footer.
2. pandoc report.md -> docx (LaTeX maths becomes native Word equations).
3. Drop the zip's folder entries (Word refuses them through some co-editing services).
"""
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPORT = HERE.parent
F = "Harding Text Web Regular"
OUT = REPORT / "bowstring_arm_report.docx"

W = 'xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main"'


def rpr(size=None, bold=False, italic=False, color=None, font=F):
    s = f'<w:rFonts w:ascii="{font}" w:hAnsi="{font}" w:cs="{font}" w:eastAsia="{font}"/>'
    s += "<w:b/><w:bCs/>" if bold else ""
    s += "<w:i/><w:iCs/>" if italic else ""
    s += f'<w:color w:val="{color}"/>' if color else ""
    s += f'<w:sz w:val="{size}"/><w:szCs w:val="{size}"/>' if size else ""
    return f"<w:rPr>{s}</w:rPr>"


def ppr(before=0, after=120, line=276, keep=False, jc=None, ind=None, outline=None):
    s = '<w:keepNext/>' if keep else ""
    s += f'<w:spacing w:before="{before}" w:after="{after}" w:line="{line}" w:lineRule="auto"/>'
    s += ind or ""
    s += f'<w:jc w:val="{jc}"/>' if jc else ""
    s += f'<w:outlineLvl w:val="{outline}"/>' if outline is not None else ""
    return f"<w:pPr>{s}</w:pPr>"


def pstyle(sid, name, based="Normal", nxt=None, p="", r="", q=True):
    return (f'<w:style w:type="paragraph" w:customStyle="1" w:styleId="{sid}">'
            f'<w:name w:val="{name}"/><w:basedOn w:val="{based}"/>'
            + (f'<w:next w:val="{nxt}"/>' if nxt else "") + (
                "<w:qFormat/>" if q else "") + p + r + "</w:style>")


def cstyle(sid, name, r=""):
    return (f'<w:style w:type="character" w:customStyle="1" w:styleId="{sid}">'
            f'<w:name w:val="{name}"/><w:basedOn w:val="DefaultParagraphFont"/>{r}</w:style>')


def styles_xml():
    border = ('<w:top w:val="single" w:sz="6" w:space="0" w:color="000000"/>'
              '<w:bottom w:val="single" w:sz="6" w:space="0" w:color="000000"/>')
    s = [f'<?xml version="1.0" encoding="UTF-8" standalone="yes"?><w:styles {W}>',
         '<w:docDefaults><w:rPrDefault>' + rpr(22)[7:-8].join(["<w:rPr>", "</w:rPr>"]) +
         '<w:lang w:val="en-GB"/></w:rPrDefault>' if False else
         '<w:docDefaults><w:rPrDefault><w:rPr>'
         f'<w:rFonts w:ascii="{F}" w:hAnsi="{F}" w:cs="{F}" w:eastAsia="{F}"/>'
         '<w:sz w:val="20"/><w:szCs w:val="20"/><w:lang w:val="en-GB"/></w:rPr></w:rPrDefault>'
         '<w:pPrDefault><w:pPr><w:spacing w:after="120" w:line="276" w:lineRule="auto"/>'
         '</w:pPr></w:pPrDefault></w:docDefaults>',
         '<w:style w:type="paragraph" w:default="1" w:styleId="Normal"><w:name w:val="Normal"/>'
         '<w:qFormat/></w:style>',
         '<w:style w:type="character" w:default="1" w:styleId="DefaultParagraphFont">'
         '<w:name w:val="Default Paragraph Font"/><w:uiPriority w:val="1"/><w:semiHidden/>'
         '</w:style>',
         pstyle("BodyText", "Body Text", p=ppr(0, 120)),
         pstyle("FirstParagraph", "First Paragraph", "BodyText", "BodyText"),
         pstyle("Compact", "Compact", "BodyText", p=ppr(20, 20, 240)),
         pstyle("Title", "Title", nxt="BodyText", p=ppr(0, 200, 276), r=rpr(40, bold=True)),
         pstyle("Subtitle", "Subtitle", "Title", "BodyText", p=ppr(0, 160, 276),
                r=rpr(26)),
         pstyle("Author", "Author", nxt="BodyText", p=ppr(0, 60, 276), r=rpr(22)),
         pstyle("Date", "Date", nxt="BodyText", p=ppr(0, 200, 276), r=rpr(20, color="52514E")),
         pstyle("AbstractTitle", "Abstract Title", nxt="Abstract", p=ppr(240, 60, 276, True),
                r=rpr(22, bold=True)),
         pstyle("Abstract", "Abstract", nxt="BodyText", p=ppr(120, 240, 276),
                r=rpr(20, bold=True)),
         pstyle("Affiliation", "Affiliation", nxt="BodyText", p=ppr(0, 40, 276),
                r=rpr(18, color="3A3A38")),
         pstyle("Bibliography", "Bibliography", p=ppr(0, 60, 276,
                ind='<w:ind w:left="400" w:hanging="400"/>'), r=rpr(19)),
         pstyle("Heading1", "heading 1", nxt="BodyText",
                p=ppr(440, 160, 276, True, outline=0), r=rpr(30, bold=True)),
         pstyle("Heading2", "heading 2", nxt="BodyText",
                p=ppr(300, 100, 276, True, outline=1), r=rpr(25, bold=True)),
         pstyle("Heading3", "heading 3", nxt="BodyText",
                p=ppr(220, 60, 276, True, outline=2), r=rpr(22, bold=True)),
         pstyle("Heading4", "heading 4", nxt="BodyText",
                p=ppr(160, 40, 276, True, outline=3), r=rpr(22, italic=True)),
         pstyle("BlockText", "Block Text", p=ppr(60, 120, 300,
                ind='<w:ind w:left="400" w:right="400"/>'), r=rpr(20)),
         pstyle("FootnoteText", "Footnote Text", p=ppr(0, 40, 240), r=rpr(18)),
         pstyle("Caption", "caption", p=ppr(60, 240, 252), r=rpr(18)),
         pstyle("TableCaption", "Table Caption", "Caption", p=ppr(240, 100, 252, True),
                r=rpr(18)),
         pstyle("ImageCaption", "Image Caption", "Caption", p=ppr(60, 280, 252), r=rpr(18)),
         pstyle("Figure", "Figure", p=ppr(240, 60, 240, True, jc="center")),
         pstyle("CaptionedFigure", "Captioned Figure", "Figure", p=ppr(240, 60, 240, True,
                jc="center")),
         pstyle("DefinitionTerm", "Definition Term", p=ppr(0, 0, 276, True), r=rpr(22, True)),
         pstyle("Definition", "Definition", p=ppr(0, 120, 276)),
         pstyle("TOCHeading", "TOC Heading", "Heading1", "BodyText", q=False),
         cstyle("Hyperlink", "Hyperlink", '<w:rPr><w:color w:val="1F4E79"/></w:rPr>'),
         cstyle("FootnoteReference", "Footnote Reference",
                '<w:rPr><w:vertAlign w:val="superscript"/></w:rPr>'),
         cstyle("VerbatimChar", "Verbatim Char",
                '<w:rPr><w:rFonts w:ascii="Consolas" w:hAnsi="Consolas"/><w:sz w:val="19"/>'
                '</w:rPr>'),
         cstyle("BodyTextChar", "Body Text Char"),
         cstyle("SectionNumber", "Section Number"),
         '<w:style w:type="table" w:default="1" w:styleId="TableNormal"><w:name w:val="Normal '
         'Table"/><w:tblPr><w:tblInd w:w="0" w:type="dxa"/><w:tblCellMar><w:top w:w="0" '
         'w:type="dxa"/><w:left w:w="108" w:type="dxa"/><w:bottom w:w="0" w:type="dxa"/>'
         '<w:right w:w="108" w:type="dxa"/></w:tblCellMar></w:tblPr></w:style>',
         '<w:style w:type="table" w:customStyle="1" w:styleId="Table"><w:name w:val="Table"/>'
         '<w:basedOn w:val="TableNormal"/><w:rPr><w:sz w:val="18"/><w:szCs w:val="18"/></w:rPr>'
         '<w:tblPr><w:tblBorders>' + border + '</w:tblBorders><w:tblCellMar>'
         '<w:top w:w="30" w:type="dxa"/><w:left w:w="80" w:type="dxa"/>'
         '<w:bottom w:w="30" w:type="dxa"/><w:right w:w="80" w:type="dxa"/></w:tblCellMar>'
         '</w:tblPr><w:tblStylePr w:type="firstRow"><w:rPr><w:b/><w:bCs/></w:rPr><w:tcPr>'
         '<w:tcBorders><w:bottom w:val="single" w:sz="4" w:space="0" w:color="000000"/>'
         '</w:tcBorders></w:tcPr></w:tblStylePr></w:style>',
         "</w:styles>"]
    return "".join(s)


FOOTER = (f'<?xml version="1.0" encoding="UTF-8" standalone="yes"?><w:ftr {W}>'
          '<w:p><w:pPr><w:jc w:val="center"/></w:pPr><w:r><w:rPr><w:sz w:val="18"/></w:rPr>'
          '<w:fldChar w:fldCharType="begin"/></w:r><w:r><w:rPr><w:sz w:val="18"/></w:rPr>'
          '<w:instrText xml:space="preserve"> PAGE </w:instrText></w:r><w:r><w:rPr>'
          '<w:sz w:val="18"/></w:rPr><w:fldChar w:fldCharType="separate"/></w:r><w:r><w:rPr>'
          '<w:sz w:val="18"/></w:rPr><w:t>1</w:t></w:r><w:r><w:rPr><w:sz w:val="18"/></w:rPr>'
          '<w:fldChar w:fldCharType="end"/></w:r></w:p></w:ftr>')

SECTPR = ('<w:sectPr><w:footerReference w:type="default" r:id="rIdFtr1" '
          'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"/>'
          '<w:footnotePr><w:numRestart w:val="eachSect"/></w:footnotePr>'
          '<w:pgSz w:w="11906" w:h="16838"/>'
          '<w:pgMar w:top="1361" w:right="1304" w:bottom="1361" w:left="1304" w:header="709" '
          'w:footer="709" w:gutter="0"/>'
          '<w:cols w:space="708"/></w:sectPr>')


def reference_doc(path):
    src = HERE / "ref_default.docx"
    if not src.exists():
        subprocess.run(["pandoc", "-o", str(src), "--print-default-data-file",
                        "reference.docx"], check=True)
    zin = zipfile.ZipFile(src)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "word/styles.xml":
                data = styles_xml().encode()
            elif item.filename == "word/document.xml":
                s = data.decode()
                s = re.sub(r"<w:sectPr>.*?</w:sectPr>", SECTPR, s, flags=re.S)
                data = s.encode()
            elif item.filename == "word/_rels/document.xml.rels":
                s = data.decode().replace(
                    "</Relationships>",
                    '<Relationship Id="rIdFtr1" Type="http://schemas.openxmlformats.org/'
                    'officeDocument/2006/relationships/footer" Target="footer1.xml"/>'
                    "</Relationships>")
                data = s.encode()
            elif item.filename == "[Content_Types].xml":
                s = data.decode().replace(
                    "</Types>",
                    '<Override PartName="/word/footer1.xml" ContentType="application/'
                    'vnd.openxmlformats-officedocument.wordprocessingml.footer+xml"/></Types>')
                data = s.encode()
            zout.writestr(item, data)
        zout.writestr("word/footer1.xml", FOOTER)


def strip_dirs(path):
    """Drop folder entries; put m:count before m:mcJc (pandoc writes them in the wrong
    schema order)."""
    tmp = path.with_suffix(".tmp")
    with zipfile.ZipFile(path) as zin, zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as zout:
        for item in zin.infolist():
            if item.filename.endswith("/"):
                continue
            data = zin.read(item.filename)
            if item.filename == "word/document.xml":
                data = re.sub(rb"(<m:mcJc [^>]*/>)(<m:count [^>]*/>)", rb"\2\1", data)
            elif item.filename == "[Content_Types].xml" and b'Extension="png"' not in data:
                data = data.replace(b'<Default Extension="xml"',
                                    b'<Default Extension="png" ContentType="image/png" />'
                                    b'<Default Extension="xml"', 1)
            zout.writestr(item, data)
    tmp.replace(path)


def compress(nums):
    """[1, 2, 3, 5] -> '1–3,5'."""
    nums = sorted(set(nums))
    out, i = [], 0
    while i < len(nums):
        j = i
        while j + 1 < len(nums) and nums[j + 1] == nums[j] + 1:
            j += 1
        out.append(str(nums[i]) if j == i else (f"{nums[i]},{nums[j]}" if j == i + 1
                                                 else f"{nums[i]}–{nums[j]}"))
        i = j + 1
    return ",".join(out)


def cite(text, refs):
    order = []

    def sub(m):
        keys = [k.strip() for k in m.group(1).split(",")]
        for k in keys:
            if k not in refs:
                raise KeyError(f"unknown reference {k}")
            if k not in order:
                order.append(k)
        return "^" + compress([order.index(k) + 1 for k in keys]) + "^"
    text = re.sub(r"\{\{([a-z0-9_,\s]+)\}\}", sub, text)
    missing = [k for k in order if not refs[k]]
    if missing:
        raise ValueError(f"references not filled in yet: {missing}")
    lst = "\n".join(f"{i + 1}. {refs[k]}" for i, k in enumerate(order))
    return text.replace("{{REFERENCES}}", "::: {custom-style=\"Bibliography\"}\n" + lst
                        + "\n:::"), order


def tables():
    import json
    sys.path.insert(0, str(REPORT / "src"))
    D = json.loads((REPORT / "src" / "sample_design.json").read_text())
    t = {}
    rows = ["Table: **Table 2 | The robot's performance for a sample design: carbon-fibre strips and "
            "Kevlar tendons, L = 0.2 m.** The strip thickness is set by the strain limit "
            "(fatigue strength at about 10^7^ cycles divided by 1.5) at a design curvature 1.25 "
            f"times the largest in the tasks (κ~d~L = {D['kappa_d_L']:.1f}). With the payload mass "
            "below, every simulated time history holds in seconds; a heavier payload slows all "
            "motions by the square root of the mass ratio. Errors are from the console runs "
            "(baseline set-up unless stated) against the plant's true pose. Representative "
            "handbook properties, not qualified allowables.", "",
            "| Quantity | Non-dimensional | Sample design |",
            "|----------------------------------------|----------------------|----------------------------------|"]
    for q, nd, phys in D["rows"]:
        rows.append(f"| **{q}** | | |" if nd is None else f"| {q} | {nd} | {phys} |")
    t["TABLE_SAMPLE"] = "\n".join(rows)
    from runs import MAN, state  # noqa: E402
    desc = {
        "A_figure8": "Figure-eight, baseline", "A_rectangle": "Waiter (rounded rectangle)",
        "A_wrist": "Wrist", "A_text": "Writing, payload aimed", "A_circle_free":
        "Circle, free angle, 16 s", "A_hold_kicks": "Hold, three pushes 0.4", "A_line": "Line",
        "B_perfect": "Perfect state", "B_imu_only": "IMU only", "B_enc_only": "Encoders only",
        "C_PD_mis": "PD, robot 10% stiffer", "C_PID_mis": "PID, robot 10% stiffer",
        "C_PIDqs_mis": "PID, static feedforward, robot 10% stiffer",
        "C_PD_mis_perfect": "PD, perfect state, robot 10% stiffer",
        "C_PID_mis_perfect": "PID, perfect state, robot 10% stiffer", "C_PD_match": "PD",
        "C_PIDqs_match": "PID, static feedforward", "D_model_rk4": "Model plant, explicit RK4",
        "D_sofa_beams": "SOFA beams, PID", "D_sofa_beams_PD": "SOFA beams, PD",
        "D_sofa_beams_perfect": "SOFA beams, perfect state",
        "D_sofa_beams_imu": "SOFA beams, IMU only", "D_sofa_cosserat": "SOFA Cosserat, PID",
        "D_sofa_cosserat_perfect": "SOFA Cosserat, perfect state",
        "G_tactical_enc": "Tactical IMU + encoders", "G_mems_enc": "Consumer IMU + encoders",
        "G_tactical_imu": "Tactical IMU only", "G_mems_imu": "Consumer IMU only"}
    rows = ["Table: **Extended Data Table 2 | Every single console run.** Figure-eight unless the "
            "task is named; baseline set-up (model plant, implicit, navigation-grade IMU and "
            "encoders, PID) except as stated. Errors against the plant's true state. The sweeps "
            "behind Figs. 6e,f and 7 are plotted in full.", "",
            "| Run | Mean error (10^−3^ L) | Max error (10^−3^ L) | Max angle error (°) | "
            "Max tension | Controller (ms, mean / 99%) | Outcome |",
            "|----------------------------|-----|-----|-----|-----|-------|------------|"]
    for n, rid in MAN["runs"].items():
        st = state(rid)
        s = st["summary"]
        out = "completed" if st["state"] == "done" else f"lost at {s['simulated']:.1f} s"
        rows.append(f"| {desc[n]} | {s['err_mean'] * 1e3:.2f} | {s['err_max'] * 1e3:.2f} | "
                    f"{s['psi_err_max_deg']:.2f} | {s['T_max']:.2f} | {s['ctrl_ms_mean']:.1f} / "
                    f"{s['ctrl_ms_p99']:.1f} | {out} |")
    t["TABLE_RUNS"] = "\n".join(rows)
    return t


ITALIC = [("m = 0.1", "*m* = 0.1"), ("I = 0.009", "*I* = 0.009"),
          ("(x, y, ψ)", "(*x*, *y*, *ψ*)"), ("n = 3", "*n* = 3"), ("n − 3", "*n* − 3"),
          ("3n + 3", "3*n* + 3"), ("4n unknowns", "4*n* unknowns"), ("2n − 3", "2*n* − 3"),
          ("3n equations", "3*n* equations"), ("3(n − 1)", "3(*n* − 1)"),
          ("m *ω*", "*m* *ω*"), ("√(m/|k|)", "√(*m*/|*k*|)"), ("|y| < 0.8 and x > 0",
          "|*y*| < 0.8 and *x* > 0"), ("at x between", "at *x* between"),
          ("M = Bθ′", "*M* = *Bθ*′"), ("with θ the tangent", "with *θ* the tangent"),
          ("x = y = θ = 0 and M = M~0~ at s = 0", "*x* = *y* = *θ* = 0 and *M* = *M*~0~ at "
           "*s* = 0"), ("to s = 1", "to *s* = 1"), ("tension T does", "tension *T* does"),
          ("a tension T is sent as T Δt", "a tension *T* is sent as *T* Δ*t*"),
          ("segments of length L", "segments of length *L*"), ("of L = 0.2 m", "of *L* = 0.2 m"),
          ("has L = 0.2 m", "has *L* = 0.2 m"), ("with L = 0.2 m", "with *L* = 0.2 m"),
          ("a curvature κh/2", "a curvature *κh*/2"), ("Strain κh/2", "Strain *κh*/2"),
          ("ε = κh/2", "*ε* = *κh*/2"), ("h = 2ε", "*h* = 2*ε*"), ("thickness h ", "thickness *h* "),
          ("width b ", "width *b* "), ("width b,", "width *b*,"), ("gap g.", "gap *g*."), ("B = 2E bh³/12", "*B* = 2*E bh*³/12"),
          ("M = d(T⁺ − T⁻)", "*M* = *d*(*T*⁺ − *T*⁻)")]


def italicise(text):
    """Italic single-letter variables in running text (Nature style), outside maths."""
    parts = re.split(r"(\$\$.*?\$\$|\$[^$\n]+?\$|\]\(figures/[^)]*\))", text, flags=re.S)
    for i in range(0, len(parts), 2):
        p = parts[i]
        p = re.sub(r"(?<![\*\w\\^~])([A-Za-zα-ωΑ-Ω])~([^~\s]+)~", r"*\1*~\2~", p)
        for a, b in ITALIC:
            p = p.replace(a, b)
        parts[i] = p
    return "".join(parts)


def prepare():
    sys.path.insert(0, str(HERE))
    from refs import REFS
    parts = sorted((REPORT / "src_md").glob("*.md"))
    text = "\n\n".join(p.read_text() for p in parts)
    for k, v in tables().items():
        text = text.replace("{{" + k + "}}", v)
    text, order = cite(text, REFS)
    text = italicise(text)
    out = HERE / "report.md"
    out.write_text(text)
    print(f"{len(order)} references cited")
    return out


def main():
    ref = HERE / "reference.docx"
    reference_doc(ref)
    md = prepare()
    cmd = ["pandoc", str(md), "-f",
           "markdown+superscript+subscript+tex_math_dollars+pipe_tables+implicit_figures"
           "+link_attributes+fenced_divs+bracketed_spans",
           "-t", "docx", "--reference-doc", str(ref), "--resource-path", str(REPORT),
           "-o", str(OUT)]
    subprocess.run(cmd, check=True)
    strip_dirs(OUT)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
