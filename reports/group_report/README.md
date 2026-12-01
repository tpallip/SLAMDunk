# Short research paper template

A three-A4-page scientific-report scaffold with a large academic-style title,
anonymous student-number author line, and compact two-column body. This is an
original generic paper layout, not a reproduction of a publisher's template.

## Editing

1. Open `main.tex`. Replace the title and each author placeholder with a
   seven-digit student number, retaining any leading zero. Three author slots
   are supplied; add or remove slots as appropriate. Do not supply names.
2. Replace all instructional prose, table guidance, and figure captions with
   your own account. The five sections are Introduction, Implementation,
   Experimental method, Results, and Discussion and conclusion.
3. Replace the implementation placeholder with a state-transition diagram,
   flow-chart, or pseudocode. Supply two results plots; a third is optional.
4. Replace each variables-table description with the actual variables and
   their values, units, measurement methods, or controls. Define calculated
   metrics separately and describe the trial procedure and repeats.
5. Identify supporting original numeric data, capture code, implementation,
   and analysis files. Keep real-robot measurements and simulation predictions
   distinguishable. Remove identifying names from visible material and metadata.
6. Keep the finished paper within three pages, including references and the
   evidence note. Column breaks distribute the scaffold over three pages;
   move or remove `\NextPaperColumn` commands as your content develops. They
   are not fixed section budgets. The template does not truncate excess pages.

The supplied guidance is deliberately instructional, not a sample investigation
or fabricated result. Replace it rather than appending answers beneath it.
Blank space in the scaffold is available for your own explanation. Retain the
10-point body type and margins; edit the content to fit.

## Figures

Place images in `figures/`. For example:

```latex
\PaperFigure[76mm]{figures/position-error.pdf}{Unused placeholder heading}
  {Unused placeholder guidance}
  {Final-position error over ten trials for each condition. Points show
   individual trials; the line shows the median.}
  {fig:position-error}
```

The caption above illustrates syntax only; report your actual trial count and
statistics. An empty image argument produces the labelled box. A supplied
image replaces that box; a missing file produces a compile error. PDF is useful
for line plots; PNG and JPG are also supported. Figures preserve their aspect
ratio and fit within the column width and optional maximum height. Ensure text
inside the figure remains readable at its final size.

Delete the entire optional third `\PaperFigure` command and its accompanying
paragraph if unnecessary; adjust column breaks to use the reclaimed space.
For typeset pseudocode, replace the implementation figure command with your
own pseudocode block and caption, using any required package in the preamble.

For full-width material, end `multicols*`, insert the figure or table, and begin
`multicols*` again. Remove nearby scaffold breaks as needed and check the result.
Figures are non-floating so that they stay beside their explanation.

## Build

Keep `main.tex` and `cw2026-paper.sty` together. Upload the complete ZIP to
Overleaf and select `main.tex`, or use an installed LaTeX distribution:

```sh
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

Alternatively, use `tectonic main.tex`. Tectonic resolves cross-references
automatically. The packages are standard LaTeX packages; no custom fonts,
external images, shell escape, or bibliography processor are needed for the
supplied scaffold. Recheck page count, figure/table references, overflow, and
PDF metadata after editing.

`cw2026-paper.sty` contains the layout and placeholder helpers; most students
need only edit `main.tex`. A compiled PDF preview and source ZIP are distributed
beside this directory.
