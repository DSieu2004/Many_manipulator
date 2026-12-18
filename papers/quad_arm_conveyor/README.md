# Continuous Four-Arm Conveyor Sorting With Space-Time Reservation

IEEEtran journal-format manuscript on the `four_arm_sorting` project.

- Source: [four_arm_conveyor_sorting_paper.tex](four_arm_conveyor_sorting_paper.tex)
- PDF: [build/four_arm_conveyor_sorting_paper.pdf](build/four_arm_conveyor_sorting_paper.pdf)

## Rebuild

```bash
python3 src/four_arm_sorting/scripts/paper_runs.py                      # experiments, over an hour (optional)
.venv/bin/python papers/quad_arm_conveyor/prepare_summary_figures.py    # figures, table rows, numbers
./papers/quad_arm_conveyor/build.sh                                     # PDF
```

The second command reads the stored results in `results/quad_arm_conveyor/four_arm_sorting`.
Fig. 1 comes from `render_layout.py`. Numbers in the tables and most numbers in the text are generated macros;
the sentences that interpret them, and a few values in them, are written by hand, so check the text after new runs.

## Before submission

Add the corresponding author e-mail, choose a target journal, and check its author requirements.
`IEEEtran.cls` is version 1.8b from [CTAN](https://ctan.org/pkg/ieeetran) (LPPL 1.3).
