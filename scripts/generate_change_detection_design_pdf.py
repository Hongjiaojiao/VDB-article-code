#!/usr/bin/env python3
"""Generate the restore A/B change detection module design PDF."""

from __future__ import annotations

from pathlib import Path

from generate_core_module_design_pdfs import write_pdf


REPO_ROOT = Path(__file__).resolve().parents[1]
DOCS_DIR = REPO_ROOT / "docs"
STEM = "offline_ab_excavation_change_detection_restore_module_design"


def main() -> None:
    md_path = DOCS_DIR / f"{STEM}.md"
    pdf_path = DOCS_DIR / f"{STEM}.pdf"
    markdown = md_path.read_text(encoding="utf-8")
    write_pdf(markdown, pdf_path)
    print(f"wrote {pdf_path}")


if __name__ == "__main__":
    main()
