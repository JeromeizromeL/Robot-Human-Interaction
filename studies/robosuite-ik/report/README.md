# Which joint did the robot limit?

**Jerome Johny** · [One-page brief](jerome-johny-ik-brief.pdf) · [Full report](jerome-johny-robosuite-ik.pdf) · [12-slide presentation](jerome-johny-ik-talk.pdf) · [Speaker notes](jerome-johny-ik-notes.pdf) · [Video](../figures/tiago-replay.mp4)

Read page 2 for the main finding and page 24 for a short explanation. For a live demonstration, save the [interactive lesson](../explorer.html) and open it in a browser. Move the hand target and read the torso and arm commands, then use the comparison video to discuss the cost of the correction. Pages 27–30 explain how much you can infer from commands alone. Pages 31–34 extend the motion test to 199 goal pairs and derive what low-rate recordings can prove. Use the [tracking viewer](../tracking.html) to choose any pair. Pages 35–38 explore rounding with the [41-reading CSV](../data/rounding/lift.csv) and [interactive uncertainty exercise](../rounding.html).

## Build the PDFs

Run the commands below in this directory with a full TeX Live installation including XeLaTeX, Beamer, TikZ, tcolorbox, qrcode and fontspec. Install the Open Sans, DejaVu Sans and DejaVu Sans Mono fonts. All figures are already in [the figures directory](../figures/). The speaker notes include page images from `build/talk.pdf`, so compile the slides before the notes.

```sh
mkdir -p build
for doc in report brief talk speaker-notes
do
  for pass in 1 2
  do
    xelatex -no-shell-escape -halt-on-error -interaction=nonstopmode \
      -file-line-error -output-directory=build "$doc.tex" || exit 1
  done
done
```

The outputs are `build/report.pdf`, `build/brief.pdf`, `build/talk.pdf` and `build/speaker-notes.pdf`. Two passes establish the page numbers, overlay positions, internal links and table of bookmarks. The report contains 38 pages, the deck 12 slides and the notes six pages. Font versions or a different TeX distribution can affect layout.

The [brief source](brief.tex) produces a single printable page with a QR code linking to the study. The code was checked by decoding a rendered copy of the PDF.

## Source map

| Report pages | TeX file | Purpose |
| --- | --- | --- |
| 1 | [report.tex](report.tex) | Title, typesetting and front matter |
| 2–9 | [engineering.tex](engineering.tex) | Reproducer, joint indexing, reference calculation and physics |
| 10–13 | [diagnosis.tex](diagnosis.tex) | Recovering a misrouted limit from paired queries |
| 14–16 | [optimization.tex](optimization.tex) | A bounded solve and its limitations |
| 17–22 | [groups.tex](groups.tex) | A coupled limiter with missing and damaged responses |
| 23–26 | [review.tex](review.tex) | Reproduction, speaking guide and references |
| 27–30 | [logs.tex](logs.tex) | What position commands alone reveal |
| 31–32 | [motion.tex](motion.tex) | Full tracking experiments and paired results |
| 33–34 | [peaks.tex](peaks.tex) | Inferring unseen peaks from a low-rate log |
| 35–38 | [rounding.tex](rounding.tex) | Rounded measurements, exact thresholds, efficient search and replication |

The illustrations come from the simulation and published numerical results. See the [rebuild guide](../REPRODUCE.md). Project direction by Jerome Johny with assistance from OpenAI Codex on research, code, testing and writing.
