"""Assemble the single-file guide from src/ parts and tested snippets."""
import html, re, pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent
SNIP = ROOT.parent / "snippets"


def code_block(m):
    name, lang = m.group(1), (m.group(2) or "")
    path = SNIP / name
    text = path.read_text().rstrip("\n")
    cap = f'<div class="filecap">{html.escape(path.name)}</div>'
    la = f' data-lang="{lang}"' if lang else ""
    return f'{cap}<pre{la}><code>{html.escape(text)}</code></pre>'


def build(out):
    parts = sorted((ROOT / "sections").glob("s*.html"))
    sections = "\n".join(p.read_text() for p in parts)
    sections = re.sub(r"\{\{code:([\w./-]+)(?:\|(\w+))?\}\}", code_block, sections)
    left = re.findall(r"\{\{[^}]*\}\}", sections)
    if left:
        sys.exit(f"unresolved placeholders: {left}")
    page = (ROOT / "template.html").read_text()
    page = page.replace("{{css}}", (ROOT / "style.css").read_text())
    page = page.replace("{{flashcards}}", (ROOT / "flashcards.js").read_text())
    page = page.replace("{{js}}", (ROOT / "app.js").read_text())
    page = page.replace("{{sections}}", sections)
    pathlib.Path(out).write_text(page)
    print(f"wrote {out}: {len(page)//1024} KB, {len(parts)} section files")


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else str(ROOT.parent / "build" / "index.html"))
