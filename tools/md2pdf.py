#!/usr/bin/env python3
"""把 Markdown 文档转换为 PDF（适合中文技术文档/使用说明）。

依赖（安装一次）::

    pip install markdown weasyprint

用法::

    python3 tools/md2pdf.py submission/技术文档.md submission/技术文档.pdf
    python3 tools/md2pdf.py a.md b.md --title "标题"

特性：支持表格/代码块/标题层级；使用系统 Noto Sans CJK SC 字体；A4 页边距与页码；
不依赖 LibreOffice/pandoc。
"""

from __future__ import annotations

import argparse
import os
import sys

import markdown
from weasyprint import HTML

CSS = """
@page {
  size: A4;
  margin: 18mm 16mm 18mm 16mm;
  @bottom-center { content: counter(page) " / " counter(pages); font-size: 9pt; color: #666; }
}
body {
  font-family: "Noto Sans CJK SC", "DejaVu Sans", sans-serif;
  font-size: 10.5pt;
  line-height: 1.55;
  color: #1a1a1a;
}
h1 { font-size: 20pt; margin: 0 0 8mm 0; border-bottom: 1.5pt solid #0a7; padding-bottom: 2mm; }
h2 { font-size: 14pt; margin: 7mm 0 3mm 0; color: #055; page-break-after: avoid; }
h3 { font-size: 12pt; margin: 5mm 0 2mm 0; color: #055; page-break-after: avoid; }
p { margin: 1.5mm 0; text-align: justify; }
ul, ol { margin: 1.5mm 0 1.5mm 5mm; padding-left: 4mm; }
li { margin: 0.6mm 0; }
code {
  font-family: "DejaVu Sans Mono", monospace;
  font-size: 9pt;
  background: #f2f4f4;
  padding: 0.2mm 1mm;
  border-radius: 1mm;
}
pre {
  background: #f6f8f8;
  border-left: 2.5pt solid #0a7;
  padding: 2.5mm 3mm;
  margin: 2.5mm 0;
  white-space: pre-wrap;
  word-wrap: break-word;
  page-break-inside: avoid;
}
pre code { background: none; padding: 0; font-size: 8.6pt; }
table {
  width: 100%;
  border-collapse: collapse;
  margin: 2.5mm 0;
  font-size: 9.2pt;
  page-break-inside: auto;
}
th, td { border: 0.4pt solid #9aa; padding: 1.2mm 1.6mm; vertical-align: top; text-align: left; }
th { background: #e8f4f1; font-weight: bold; }
tr { page-break-inside: avoid; }
blockquote { margin: 2mm 0; padding: 1.5mm 3mm; border-left: 2pt solid #ccc; color: #444; background: #fafafa; }
a { color: #075; text-decoration: none; word-break: break-all; }
img {
  display: block;
  max-width: 100%;
  height: auto;
  margin: 3mm auto 1.2mm auto;
  page-break-inside: avoid;
}
p > em:only-child {
  display: block;
  margin: 0 auto 2.5mm auto;
  color: #4d5c59;
  font-size: 9pt;
  text-align: center;
}
figure {
  margin: 3mm 0 4mm 0;
  page-break-inside: avoid;
  text-align: center;
}
figure img { margin: 0 auto 1.3mm auto; }
figcaption {
  font-size: 9pt;
  line-height: 1.45;
  color: #4d5c59;
  text-align: center;
  margin: 0 4mm;
}
"""


def convert(src: str, dst: str, title: str | None = None) -> None:
    with open(src, encoding="utf-8") as handle:
        text = handle.read()
    body = markdown.markdown(text, extensions=["tables", "fenced_code", "sane_lists", "nl2br"])
    doc_title = title or os.path.splitext(os.path.basename(src))[0]
    html = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{doc_title}</title>
<style>{CSS}</style></head><body>{body}</body></html>"""
    os.makedirs(os.path.dirname(os.path.abspath(dst)) or ".", exist_ok=True)
    HTML(string=html, base_url=os.path.dirname(os.path.abspath(src))).write_pdf(dst)
    size_kb = os.path.getsize(dst) / 1024
    print(f"[pdf] {src} -> {dst} ({size_kb:.0f} KB)")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("src")
    parser.add_argument("dst", nargs="?")
    parser.add_argument("--title", default=None)
    args = parser.parse_args()
    dst = args.dst or os.path.splitext(args.src)[0] + ".pdf"
    convert(args.src, dst, args.title)
    return 0


if __name__ == "__main__":
    sys.exit(main())
