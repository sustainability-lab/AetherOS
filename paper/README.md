# Paper: COMSNETS 2027 (Posters & Demos), camera-ready

*AetherOS: Reboot-Free Python and C with Per-Run Limits on Live Microcontroller Nodes*
Ojas Gupta (Indian Institute of Technology Gandhinagar), Nipun Batra (Indian Institute of Technology Gandhinagar),
Gautam Gupta and Gulprit Singh (Reliance Industries Limited).

- [`camera_ready.pdf`](camera_ready.pdf): the camera-ready version (4 pages + 1 page of references).
- [`camera_ready.tex`](camera_ready.tex): its source. Build with `pdflatex camera_ready.tex` (twice);
  `IEEEtran.cls` and the figure crops are in this folder.
- [`summary_of_changes.pdf`](summary_of_changes.pdf): how the camera-ready version addresses the
  reviewers' comments (source: `summary_of_changes.tex`).
- [`slides/slides.pdf`](slides/slides.pdf): the 11-slide presentation of the paper
  (`slides/slides.html` opens in a browser; it uses the screenshots in this folder).

Table IV and the *Multi-hop results* paragraph were measured with the relay build on this
branch: the ten-board rows as in [`../demo/README.md`](../demo/README.md), and the first block
(every system on two boards) as in [`../demo/b2b/README.md`](../demo/b2b/README.md). All other
numbers were measured with the firmware on `main`.

This is the accepted version. The published version will appear in IEEE Xplore.
