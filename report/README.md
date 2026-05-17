# Project Report

LaTeX source for the bilateral teleop project report.

## Build

Any LaTeX distribution (TeX Live, MacTeX, MiKTeX). With `latexmk`:

```bash
cd report
latexmk -pdf main.tex
```

Or directly with `pdflatex` (run twice for the table-of-contents / refs):

```bash
cd report
pdflatex main.tex
pdflatex main.tex
```

Output: `main.pdf`.

## Files

- `main.tex` — single-file report. Sections: Topic, Background, Implementation, Results, Discussion, Conclusion, Video, References.
- `figures/` — drop any figures here (currently empty; report has no embedded images yet, only one ASCII status-display listing).

## To do before submission

- [ ] Insert the video URL in the "Video" section (search for `[to be inserted]`).
- [ ] Optional: add screenshots of the live status display and/or photos of the SO-101 setup to `figures/` and `\includegraphics` them in.
- [ ] Optional: add a system architecture diagram (three-regime block diagram).
- [ ] Update author info / institutional affiliation in the title block.
- [ ] Confirm references render correctly; arXiv IDs and PR links are placeholders that compile but should be verified.

## Length

Currently about 6-7 printed pages with default 11pt + 1in margins. Exceeds the
5-page minimum with headroom; could be tightened or expanded as needed.
