# Working on these notes

Public course notes, written in Markdown and published by GitHub Pages (Jekyll) from the `main` branch. How to publish and how to
update the PDF is in the README, follow it:

@README.md

## Rules

- Pushing to `main` changes the public website. Ask before pushing.
- There is one PDF, `manipulation-notes.pdf`, and it is always replaced in place. Never add a second or dated copy, and don't rename
  or move it: the home page, the citation tags, and Google Scholar all point to this address. Only make it with `script/make-pdf.py`.
- Keep the PDF under 5 MB, Google Scholar skips larger files. The script checks this.
- Don't remake the PDF for every edit, each version stays in the git history (about 4 MB). Ask if it is time when a chapter is added or
  reworked.
- Keep the language and tone of the existing chapters: informal, first person plural, short explanations with an intuition before the maths.
- The notes are CC BY 4.0, so figures must be our own. Don't copy figures or photos from papers, books, or slides, draw them again.
- Check equations and references before adding them. Don't add full solutions to homework problems.

## Adding a chapter

1. Add the page to the folder of its part (`mechanics/`, `planning-controls/`, `perception/`, `learning/`), with the same front matter as the
   other chapters (`layout`, `title`, and `math: true`). Figures go in the `figures/` folder next to it.
2. Link it in the table of contents in `index.md`. The PDF takes its chapters and their order from there, and needs the
   "Table of Contents" and "Preface" headings to keep their names.
3. Add new references to `references.md` in alphabetical order, with an anchor such as `<a id="erdmann1994"></a>`. Link to them as
   `[Erdmann (1994)](../references.md#erdmann1994)`.

## Writing maths

Kramdown processes the text before MathJax does, and it can silently break equations:

- Inline `$...$` breaks when it has several subscripts, `}_{`, or `\{`. Use inline `$$...$$` in these cases, it stays inline.
- Inside of `<figcaption>` it is the opposite: only `$...$` works. Links there must be HTML and point to the `.html` page, for example
  `<a href="../references.html#erdmann1994">`.
- Use `\lvert x \rvert` and `\lVert x \rVert`, a plain `|` can turn the line into a table.
- Once a change is published, look at the page in a browser and check that no raw LaTeX is left.

## Notation

- Vectors `\mathbf{x}`, Greek vectors `\boldsymbol{\lambda}`, matrices `\mathrm{M}`, sets `\mathcal{S}`.
- $\psi$ is the distance between objects, $\epsilon$ restitution, and the contact Jacobian $\mathrm{J}_c$ maps contact forces to
  object wrenches, so $\mathrm{J}_c^T$ maps object velocities to contact velocities.
- In learning: state $\mathbf{s}_t$, observation $\mathbf{o}_t$, policy $\pi_\theta$, expert $\pi^*$, teacher $\pi_T$.
- Look at `mechanics/preliminaries.md` before introducing a new symbol.
