# Paper

**Auto-Routing for Force-Directed Dataflow Graphs**: [read the PDF](./main.pdf). It is kept in the repository, so rebuild it and commit it together with
changes to the text or the figures.

| Command | What it does |
|---|---|
| `make` | Builds `main.pdf` |
| `make watch` | Rebuilds whenever a file changes |
| `make arxiv` | Writes `arxiv.tar.gz`, the source to upload to arXiv |
| `make clean` | Removes everything built except `main.pdf` |

- `main.tex`: title, authors, abstract, and the order of the sections
- `preamble.tex`: packages and notation
- `sections/`: the text, one file per section
- `figures/`: TikZ drawings; those in `figures/drawn/` are made by `scripts/figures.mjs`
- `references.bib`: the bibliography
- `scripts/`: the experiments

Mark unfinished text with `\todo{...}`. `make arxiv` stops while any are left. It also
strips comments, since arXiv makes the source public, and checks that the packed source
builds on its own.

On Ubuntu, the build needs `texlive-latex-extra`, `texlive-pictures`, `texlive-science`,
`texlive-extra-utils`, `latexmk`, `lmodern`, and `make`.

## Experiments

Run `npm install` in the repository's root (for the library's dependencies) and in `scripts/`
(for libavoid-js, the router the paper compares with; it is LGPL and used only here). Then, in `scripts/`:

| Command | What it does |
|---|---|
| `node check-forces.mjs` | Checks the formulas of the appendix against the library |
| `node measure.mjs NAME` | Prints one experiment: `layout`, `router`, `sweep`, `unify`, `change`, `motion`, `scale`, `stages`, `limit`, `shares`, or `large` (about ten minutes) |
| `node figures.mjs` | Draws the figures in `figures/drawn/` |

`results/` holds the output that the paper's tables and figures were made from. Everything but the times is the same on every run.
