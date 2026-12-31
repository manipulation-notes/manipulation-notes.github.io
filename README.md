# manipulation-notes.github.io

Course notes for Introduction to Robotic Manipulation, published at https://manipulation-notes.github.io

The notes are the Markdown files in this repository. Pushing to `main` publishes them.

## Updating the PDF

There is one PDF of the notes, [manipulation-notes.pdf](manipulation-notes.pdf). It is made from the published website, and making it
again replaces the old one, so its address never changes. It does not update by itself. Small edits can wait, update it when the notes
have changed enough to matter, for example after a new chapter or at the end of a semester:

1. Change the "Last updated" date in `index.md` and push. This date is also printed on the PDF.
2. Once the website shows your changes, run `python3 script/make-pdf.py`.
3. Commit and push `manipulation-notes.pdf`.

The script needs Google Chrome and Ghostscript, see the top of [script/make-pdf.py](script/make-pdf.py). New chapters are
included as soon as they are linked in the table of contents on the home page.

## License

The notes are licensed under [CC BY 4.0](LICENSE): anyone can share and adapt them as long as they give credit. The photos of
robots, and the few figures that come from other works, are not covered by the license. New figures should be our own.

## Once a year

Change the `year` under `citation` in `_config.yml`, and the copyright years in `index.md`. The "How to cite" page, the Google Scholar
tags, and the PDF all follow `_config.yml`.
