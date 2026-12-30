# manipulation-notes.github.io

Course notes for Introduction to Robotic Manipulation, published at https://manipulation-notes.github.io

## Updating the PDF

[manipulation-notes.pdf](manipulation-notes.pdf) is made from the published website. After changing the notes:

1. Change the "Last updated" date in `index.md` and push. This date is also printed on the PDF.
2. Once the website shows your changes, run `python3 script/make-pdf.py`.
3. Commit and push `manipulation-notes.pdf`.

The script needs Google Chrome and Ghostscript, see the top of [script/make-pdf.py](script/make-pdf.py). New chapters are
included as soon as they are linked in the table of contents on the home page. The title, year, and address used for citations are set in `_config.yml`.
