#!/usr/bin/env python3
"""Generate the multi-source voxel fusion design PDF from the Markdown source."""

from __future__ import annotations

import argparse
import re
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont
from reportlab.platypus import (
    PageBreak,
    Paragraph,
    Preformatted,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
SOURCE = REPO_ROOT / "docs" / "multi_source_voxel_fusion_module_design.md"
OUTPUT = REPO_ROOT / "docs" / "multi_source_voxel_fusion_module_design.pdf"


def register_fonts() -> str:
    try:
        pdfmetrics.registerFont(UnicodeCIDFont("STSong-Light"))
        return "STSong-Light"
    except Exception:
        pass
    return "Helvetica"


def esc(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
    )


def inline_markup(text: str) -> str:
    text = esc(text)
    text = re.sub(r"`([^`]+)`", r"<font name='Courier'>\1</font>", text)
    text = re.sub(r"\*\*([^*]+)\*\*", r"<b>\1</b>", text)
    return text


def split_table_row(line: str) -> list[str]:
    line = line.strip()
    if line.startswith("|"):
        line = line[1:]
    if line.endswith("|"):
        line = line[:-1]
    return [cell.strip() for cell in line.split("|")]


def is_separator_row(line: str) -> bool:
    cells = split_table_row(line)
    return bool(cells) and all(re.fullmatch(r":?-{3,}:?", c) for c in cells)


def build_styles(font_name: str):
    styles = getSampleStyleSheet()
    styles.add(
        ParagraphStyle(
            name="DocTitle",
            parent=styles["Title"],
            fontName=font_name,
            fontSize=20,
            leading=26,
            spaceAfter=10,
            alignment=TA_LEFT,
        )
    )
    styles.add(
        ParagraphStyle(
            name="Heading1CJK",
            parent=styles["Heading1"],
            fontName=font_name,
            fontSize=15,
            leading=20,
            spaceBefore=12,
            spaceAfter=6,
        )
    )
    styles.add(
        ParagraphStyle(
            name="Heading2CJK",
            parent=styles["Heading2"],
            fontName=font_name,
            fontSize=12,
            leading=16,
            spaceBefore=8,
            spaceAfter=4,
        )
    )
    styles.add(
        ParagraphStyle(
            name="BodyCJK",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=9.2,
            leading=14,
            spaceAfter=4,
        )
    )
    styles.add(
        ParagraphStyle(
            name="BulletCJK",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=9.2,
            leading=14,
            leftIndent=12,
            firstLineIndent=-8,
            spaceAfter=2,
        )
    )
    styles.add(
        ParagraphStyle(
            name="TableCJK",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=8.0,
            leading=10,
        )
    )
    styles.add(
        ParagraphStyle(
            name="CodeCJK",
            parent=styles["Code"],
            fontName=font_name,
            fontSize=7.6,
            leading=10,
            backColor=colors.HexColor("#f6f8fa"),
            borderColor=colors.HexColor("#d0d7de"),
            borderWidth=0.4,
            borderPadding=5,
            leftIndent=0,
            rightIndent=0,
            spaceBefore=4,
            spaceAfter=6,
        )
    )
    return styles


def table_from_lines(lines: list[str], styles):
    rows = [split_table_row(line) for line in lines if not is_separator_row(line)]
    data = [[Paragraph(inline_markup(cell), styles["TableCJK"]) for cell in row] for row in rows]
    table = Table(data, repeatRows=1, hAlign="LEFT")
    table.setStyle(
        TableStyle(
            [
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#eef2f7")),
                ("TEXTCOLOR", (0, 0), (-1, 0), colors.black),
                ("GRID", (0, 0), (-1, -1), 0.3, colors.HexColor("#c9d1d9")),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("LEFTPADDING", (0, 0), (-1, -1), 4),
                ("RIGHTPADDING", (0, 0), (-1, -1), 4),
                ("TOPPADDING", (0, 0), (-1, -1), 3),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
            ]
        )
    )
    return table


def flush_paragraph(buffer: list[str], story: list, styles) -> None:
    if not buffer:
        return
    text = " ".join(part.strip() for part in buffer if part.strip())
    if text:
        story.append(Paragraph(inline_markup(text), styles["BodyCJK"]))
    buffer.clear()


def parse_markdown(markdown: str, styles) -> list:
    story: list = []
    paragraph: list[str] = []
    lines = markdown.splitlines()
    i = 0
    first_h1 = True

    while i < len(lines):
        line = lines[i]

        if line.startswith("```"):
            flush_paragraph(paragraph, story, styles)
            fence = line
            i += 1
            code_lines: list[str] = []
            while i < len(lines) and not lines[i].startswith("```"):
                code_lines.append(lines[i])
                i += 1
            story.append(Preformatted("\n".join(code_lines), styles["CodeCJK"]))
            i += 1
            continue

        if line.startswith("|") and i + 1 < len(lines) and is_separator_row(lines[i + 1]):
            flush_paragraph(paragraph, story, styles)
            table_lines = [line, lines[i + 1]]
            i += 2
            while i < len(lines) and lines[i].startswith("|"):
                table_lines.append(lines[i])
                i += 1
            story.append(table_from_lines(table_lines, styles))
            story.append(Spacer(1, 4))
            continue

        stripped = line.strip()
        if not stripped:
            flush_paragraph(paragraph, story, styles)
            i += 1
            continue

        if stripped.startswith("# "):
            flush_paragraph(paragraph, story, styles)
            if not first_h1:
                story.append(PageBreak())
            story.append(Paragraph(inline_markup(stripped[2:]), styles["DocTitle"]))
            first_h1 = False
            i += 1
            continue

        if stripped.startswith("## "):
            flush_paragraph(paragraph, story, styles)
            story.append(Paragraph(inline_markup(stripped[3:]), styles["Heading1CJK"]))
            i += 1
            continue

        if stripped.startswith("### "):
            flush_paragraph(paragraph, story, styles)
            story.append(Paragraph(inline_markup(stripped[4:]), styles["Heading2CJK"]))
            i += 1
            continue

        if stripped.startswith("- "):
            flush_paragraph(paragraph, story, styles)
            story.append(Paragraph("- " + inline_markup(stripped[2:]), styles["BulletCJK"]))
            i += 1
            continue

        paragraph.append(stripped)
        i += 1

    flush_paragraph(paragraph, story, styles)
    return story


def add_page_number(canvas, doc):
    canvas.saveState()
    canvas.setFont("Helvetica", 8)
    canvas.setFillColor(colors.HexColor("#59636e"))
    canvas.drawRightString(200 * mm, 10 * mm, f"Page {doc.page}")
    canvas.restoreState()


def first_heading(markdown: str, fallback: str) -> str:
    for line in markdown.splitlines():
        if line.startswith("# "):
            return line[2:].strip()
    return fallback


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, default=SOURCE)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--title", default="")
    args = parser.parse_args()
    font_name = register_fonts()
    styles = build_styles(font_name)
    markdown = args.source.read_text(encoding="utf-8")
    story = parse_markdown(markdown, styles)
    doc = SimpleDocTemplate(
        str(args.output),
        pagesize=A4,
        leftMargin=16 * mm,
        rightMargin=16 * mm,
        topMargin=16 * mm,
        bottomMargin=20 * mm,
        title=args.title or first_heading(markdown, args.output.stem),
        author="Codex",
    )
    doc.build(story, onFirstPage=add_page_number, onLaterPages=add_page_number)
    print(args.output)


if __name__ == "__main__":
    main()
