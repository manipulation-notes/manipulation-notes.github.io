#!/usr/bin/env python3
"""Combine all of the chapters into a single PDF.

    python3 script/make-pdf.py                   # uses the published website
    python3 script/make-pdf.py --site _site      # uses a local Jekyll build

The chapters and their order come from the table of contents on the home page, so a new chapter is picked up as soon as
it is linked there. The title, author, and the name of the PDF come from the "citation" settings in _config.yml, and the
date is the "Last updated" line on the home page.

Needs Google Chrome (or Chromium) and Ghostscript, e.g. "brew install ghostscript". If pdftotext is available
("brew install poppler"), then the table of contents also gets page numbers.
"""
import argparse, datetime, html, os, re, shutil, subprocess, sys, tempfile, urllib.parse, urllib.request

LIVE = "https://manipulation-notes.github.io/"
LICENSE = "https://creativecommons.org/licenses/by/4.0/"
MAX_MB = 5  # Google Scholar does not index files larger than this
CHROME = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "google-chrome", "chromium", "chromium-browser"]

CSS = """
@page { size: letter; margin: 22mm 20mm 20mm; @bottom-center { content: counter(page); font: 9pt Helvetica, Arial, sans-serif; color: #555; } }
@page :first { @bottom-center { content: none; } }
body { font: 10.5pt/1.5 Helvetica, Arial, sans-serif !important; color: #111; margin: 0; }
.markdown-body { font: inherit !important; max-width: none; padding: 0 !important; margin: 0 !important; }
.markdown-body h1, .markdown-body h2, .markdown-body h3, .markdown-body h4 { font-family: Helvetica, Arial, sans-serif; break-after: avoid; }
.markdown-body h1 { font-size: 15pt; } .markdown-body h2 { font-size: 13pt; } .markdown-body h3 { font-size: 11.5pt; } .markdown-body h4 { font-size: 10.5pt; }
.markdown-body h1.chapter { font-size: 21pt; margin: 0 0 14pt; }
.chapter-start { break-before: page; } .part { color: #555; font-size: 10pt; margin: 0 0 3pt !important; }
#title-page { padding-top: 62mm; text-align: center; }
.markdown-body #title-page h1 { font-size: 27pt; line-height: 1.25; border: 0; margin: 0 0 16pt; } .markdown-body #title-page .author { font-size: 18pt; margin: 0 0 26pt; }
#contents ol, #contents ul { list-style: none; padding: 0; margin: 0 0 9pt; } #contents .row { display: flex; } #contents .row span:first-child { flex: 1; }
#contents .toc-part { font-weight: bold; margin: 11pt 0 3pt; } #contents .row { padding-left: 12pt; }
figure, table, pre, mjx-container[display="true"] { break-inside: avoid; } figure { margin: 12pt 0; } figure img { max-height: 95mm; width: auto !important; max-width: 100%; }
figcaption { font-size: 9.5pt; } pre, code { font-size: 8.5pt !important; } pre { white-space: pre-wrap; } p { orphans: 2; widows: 2; } a { color: #0b4f9e; text-decoration: none; }
#references-list li { margin-bottom: 3pt; font-size: 9.5pt; }
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--site", default=LIVE, help="address of the website, or folder of a local build (default: %(default)s)")
    ap.add_argument("--out", help="where to write the PDF (default: the root of this repository)")
    a = ap.parse_args()
    if re.match("https?://", a.site):
        base = a.site.rstrip("/") + "/"
        read = lambda p: urllib.request.urlopen(base + p, timeout=60).read().decode("utf-8")
    else:
        root = os.path.realpath(a.site)
        base = "file://" + urllib.parse.quote(root) + "/"
        read = lambda p: open(os.path.join(root, p), encoding="utf-8").read()
    chrome = next((c for c in CHROME if shutil.which(c)), None)
    if not chrome or not shutil.which("gs"):
        sys.exit("Google Chrome and Ghostscript are both needed, see the top of this file.")

    home = read("index.html")
    meta = {k: html.unescape(v) for k, v in re.findall(r'<meta name="citation_(\w+)" content="([^"]*)"', home)}
    if not meta:
        sys.exit("The home page has no citation tags. If you are using the website, wait until your last push is published.")
    title, author = meta["title"], " ".join(reversed(meta["author"].split(", ")))
    d = re.search(r"Last updated: (\d+)-(\d+)-(\d+)", home)
    day = datetime.date(int(d[3]), int(d[2]), int(d[1]))
    date = f"{day:%B} {day.day}, {day.year}"
    out = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", os.path.basename(meta["pdf_url"]))

    # chapters, in the order of the table of contents: (part, name, page)
    toc = home[home.index('id="table-of-contents"'):home.index('id="preface"')]
    chapters, part, depth = [], "", 0
    for tok in re.finditer(r'<(/?)ol>|<li>([^<\n]*)|<a href="/?([^"]+\.html)">(.*?)</a>', toc):
        if tok[0] in ("<ol>", "</ol>"):
            depth += -1 if tok[1] else 1
        elif tok[3]:
            chapters.append((part if depth > 1 else "", tok[4], tok[3]))
        elif depth == 1 and tok[2].strip():
            part = tok[2].strip()
    slug = {page: re.sub(r"\W+", "-", page[:-5]) for _, _, page in chapters}

    def body(page):
        """The content of a page, with ids and links that stay unique once the pages are combined."""
        s = read(page)
        s = s[s.index("markdown-body"):]
        s = s[s.index(">") + 1:s.index('<script src="https://cdnjs')].rstrip()
        s = re.sub(r'<div class="footer.*?</div>', "", s, flags=re.S)
        s = re.sub(r"</div>$", "", s)
        s = re.sub(r'^\s*<h1><a href="[^"]*">[^<]*</a></h1>', "", s)
        me = slug.get(page, "home")
        s = re.sub(r'\bid="([^"]+)"', lambda m: f'id="{me}--{m[1]}"', s)

        def link(m):
            attr, u = m[1], html.unescape(m[2])
            if u.startswith("#"):
                return f'{attr}="#{me}--{u[1:]}"'
            if re.match(r"[a-z]+:|//", u):
                return m[0]
            full = urllib.parse.urljoin("/" + page, u)[1:]
            path, _, frag = full.partition("#")
            if attr == "href" and path in slug:
                return f'href="#{slug[path]}' + (f'--{frag}"' if frag else '"')
            return f'{attr}="{(base if attr == "src" else LIVE) + full}"'
        return re.sub(r'\b(href|src)="([^"]*)"', link, s)

    def document(pages):
        rows, last = [], None
        for i, (part, name, page) in enumerate(chapters):
            if part != last:
                rows.append(f'<div class="toc-part">{part}</div>')
                last = part
            rows.append(f'<div class="row"><span><a href="#{slug[page]}">{name}</a></span><span>{pages[i] if pages else ""}</span></div>')
        front = body("index.html")
        note = re.search(r"<p><strong>Note</strong>.*?</p>(?:\s*<p><strong>License</strong>.*?</p>)?", front, re.S)
        preface = front[front.index("</h3>", front.index('id="home--preface"')) + 5:]
        h = [f'<div id="title-page"><h1>{html.escape(title)}</h1><p class="author">{html.escape(author)}</p><p>{date}</p>'
             f'<p>The latest version of these notes is available at <a href="{LIVE}">{LIVE.rstrip("/")}</a></p>'
             f'<p>Licensed under <a href="{LICENSE}">Creative Commons Attribution 4.0</a></p></div>',
             f'<div class="chapter-start" id="contents"><h1 class="chapter">Contents</h1>{"".join(rows)}</div>',
             f'<div class="chapter-start"><h1 class="chapter">Preface</h1>{preface}{note[0] if note else ""}</div>']
        for part, name, page in chapters:
            s = body(page).lstrip()
            m = re.match(r"<h1[^>]*>(.*?)</h1>", s, re.S)
            if m:
                name, s = m[1], s[m.end():]
            if page == "references.html":  # numbered, which is what Google Scholar looks for
                s = '<div id="references-list">' + s.replace("<ul>", "<ol>").replace("</ul>", "</ol>") + "</div>"
            over = f'<p class="part">{part}</p>' if part else ""
            h.append(f'<div class="chapter-start" id="{slug[page]}">{over}<h1 class="chapter">{name}</h1>{s}</div>')
        mathjax = re.search(r"<script>\s*MathJax.*?</script>\s*<script[^>]*MathJax-script[^>]*>\s*</script>", read(chapters[0][2]), re.S)[0]
        style = re.search(r'<link rel="stylesheet" href="/?([^"]+)"', home)[1]
        return (f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>{html.escape(title)}</title>'
                f'<link rel="stylesheet" href="{style if style.startswith("http") else base + style.split("?")[0]}"><style>{CSS}</style>{mathjax}</head>'
                f'<body><div class="markdown-body">{"".join(h)}</div></body></html>')

    with tempfile.TemporaryDirectory() as tmp:
        src, raw = os.path.join(tmp, "notes.html"), os.path.join(tmp, "raw.pdf")

        def render(pages=None):
            open(src, "w", encoding="utf-8").write(document(pages))
            subprocess.run([chrome, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--generate-pdf-document-outline", "--virtual-time-budget=60000",
                            f"--user-data-dir={tmp}/profile", f"--print-to-pdf={raw}", "file://" + urllib.parse.quote(src)],
                           check=True, timeout=300, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        render()
        if shutil.which("pdftotext"):  # render again, now that we know where each chapter starts
            text = subprocess.run(["pdftotext", raw, "-"], capture_output=True, check=True).stdout.decode("utf-8", "replace").split("\f")
            flat, at, pages = [re.sub(r"\s+", " ", t).strip() for t in text], 3, []
            for part, _, page in chapters:
                s = re.match(r"\s*<h1[^>]*>(.*?)</h1>", body(page), re.S)
                want = html.unescape(re.sub("<[^>]+>", "", (part + " " if part else "") + (s[1] if s else next(n for _, n, p in chapters if p == page))))
                at = next((i for i in range(at, len(flat)) if flat[i].startswith(want)), None)
                if at is None:
                    sys.exit(f"Could not find where '{want}' starts in the PDF.")
                pages.append(at + 1)
            render(pages)
        q = lambda s: "<FEFF" + s.encode("utf-16-be").hex() + ">"
        info = os.path.join(tmp, "info.ps")
        open(info, "w").write(f"[ /Title {q(title)} /Author {q(author)} /DOCINFO pdfmark\n")
        small = os.path.join(tmp, "small.pdf")
        subprocess.run(["gs", "-q", "-dNOPAUSE", "-dBATCH", "-dSAFER", "-sDEVICE=pdfwrite", "-dCompatibilityLevel=1.6", "-dDownsampleColorImages=true", "-dColorImageDownsampleType=/Bicubic",
                        "-dColorImageResolution=125", "-dColorImageDownsampleThreshold=1.0", "-dDownsampleGrayImages=true", "-dGrayImageResolution=125", "-dGrayImageDownsampleThreshold=1.0",
                        f"-sOutputFile={small}", raw, info], check=True)
        shutil.copyfile(small, out)
    mb = os.path.getsize(out) / 1e6
    print(f"{os.path.normpath(out)}: {len(chapters)} sections, {mb:.1f} MB, dated {date}")
    if mb > MAX_MB:
        sys.exit(f"This is larger than {MAX_MB} MB, and Google Scholar will not index it. Try a lower image resolution.")


if __name__ == "__main__":
    main()
