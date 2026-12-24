# Experiment records: guidance

How we record experiments, so that anybody can check a number and do the experiment again. Version 1, 2026-12-23.
Tool: [`tools/exprec.py`](../../tools/exprec.py). Template: [`tools/exp_template.py`](../../tools/exp_template.py). All runs: [INDEX.md](INDEX.md).

## 1 The problem: how good were we?

We checked the 57 result files in `docs/design-validation/` ([legacy.csv](legacy.csv)):

| Question | Before |
|---|---|
| Which version of the code made it? | in 0 of 57 files |
| When? | 0 of 57 |
| With which software versions? | 0 of 57 |
| Which random seed? | 1 of 57 (the others: only in the code) |
| Can we find the script? | yes for 48 of 57, but none of these scripts was in git |
| Are the raw values there? | mostly only averages and percentiles |

**What this means.** Our numbers can be right, but we could not *prove* where they come from. And when somebody asks "what about the median?", we must run everything again.

Four different things are needed:

| Word | Question | Needs |
|---|---|---|
| **Traceable** | Where does this number come from? | raw data, rule, code, settings, date |
| **Repeatable** | Do I get the same number on the same computer? | seeds, versions |
| **Reproducible** | Does another person get the same with our files? | code copy, inputs, instructions |
| **Checkable** | Is the calculation right? | a second, independent calculation (Excel) |

## 2 The rules

1. **No number without a run.** Every number in a slide, paper or document names its run.
2. **Raw data first.** Save every measurement *before* you calculate an average.
3. **Never change raw data.** A mistake gives a new run, not a corrected file. Failed runs stay, marked as failed.
4. **Settings are data.** No important number is hidden in the code.
5. **Metrics are rules on raw columns** ("90th percentile of `way_mm`"), written down with the result.
6. **Question before result.** Write the question, the limits and what would prove you wrong *before* the run.
7. **Give the uncertainty.** At least repeat with other seeds or resample.
8. **Say what it does not show.** Every run has a finding with its limits.

## 3 What a run contains

One folder: `research/experiments/<date>-<time>_<name>/`

| File | Content | For whom |
|---|---|---|
| `README.md` | question, results, settings, how to repeat | everybody |
| `settings.json` | all settings, columns with units, rules of the metrics and charts, findings | program |
| `environment.json` | git commit, which source files were not committed, software versions, processor | program |
| `raw/*.npz` | raw data, **exact** numbers. This is the original | Python |
| `raw/*.csv` | the same data as text, all digits | every program |
| `metrics.csv` | every metric with rule, table, column and rows | every program |
| **`report.html`** | tables and interactive charts (Plotly), one file, no internet needed | reading, sharing |
| **`report.xlsx`** | raw data, metrics as **Excel formulas**, Excel charts | checking, own analysis |
| `code/` | copy of our source files as they were | repeating |
| `inputs/` | input files (robot model, motor list) | repeating |
| `manifest.json` | SHA-256 sum of every file | finding changes |
| `log.txt` | what the program printed | searching errors |

**Why several formats?** Each has one job. npz is exact, small and fast. CSV can still be read in 20 years. HTML is best for looking. Excel is a **second, independent calculation**: it computes every metric again from the raw sheet, and the column "Difference" must be zero.

## 4 How to work

**1. Plan.** Copy the template. Write the question and the settings.

**2. Run.**

```python
import exprec
with exprec.run("stop-test", question="Which arm stops earlier?", settings=SET, inputs=["arm.urdf"]) as x:
    x.table("stops", dict(arm=arm, way_mm=way), units=dict(way_mm="mm"), about=dict(way_mm="stop distance"))
    x.metric("stop_p90", "stops", "way_mm", "p90", by="arm", unit="mm", label="Stop, 90 % of the stops", reference="A")
    x.chart("bars", metric="stop_p90", title="Stop distance")
    x.chart("curve", "stops", y="way_mm", by="arm", title="All stops")
    x.finding("Only simulated. No collisions.")
```

**3. Check.**

```
python tools/exprec.py verify                 every run: files unchanged? metrics follow from the raw data?
python tools/exprec.py rerun stop-test        the same again, and compare every raw number
python tools/exprec.py compare RUN1 RUN2      what is different: settings, code, inputs, versions, data
python tools/exprec.py report RUN             make HTML and Excel again from the raw data
python tools/exprec.py list                   all runs
```

On Windows, Excel itself can check the workbook: `pwsh -File tools/excel_check.ps1 research\experiments\RUN`

**4. Use.** Write the run's name next to the number, for example: *load +53 % (run `20261223-113248_arm-extensions`)*.

**5. Keep.** Commit the script and the run. Git keeps everything except HTML, Excel and CSV, because `report` makes them again from the npz. For a paper, put the complete folder with all formats into an archive.

## 5 The metrics

| Rule | Meaning | Python | Excel |
|---|---|---|---|
| `mean`, `median`, `min`, `max`, `count` | as named | numpy | `AVERAGE`, `MEDIAN`, `MIN`, `MAX`, `COUNT` |
| `sd` | standard deviation of a sample | `ddof=1` | `STDEV` |
| `rms` | root of the mean square, for motor heat | numpy | `SQRT(SUMSQ/COUNT)` |
| `p90`, `p10` ... | percentile, linear between two values | `numpy.percentile` | `PERCENTILE` |
| `share>=1`, `share<=50` | how many percent of the rows | numpy | `COUNTIF/COUNT` |

A row without a value (for example "tool pose not reached") stays empty in all formats and is not counted.
**Attention:** a percentile can be defined in several ways. Write which one you use; ours is `PERCENTILE.INC` in Excel.

## 6 Charts

| Kind | Use it for |
|---|---|
| `bars` | one number per group |
| `curve` | the whole distribution: how many percent of the rows are below a value |
| `scatter` | two measured values against each other |
| `line` | a value against a setting |

- Prefer `curve` to `bars` when the spread matters. An average can hide the bad cases.
- At most 8 lines in one chart, otherwise the colours cannot be told apart (the tool refuses more; choose with `only=`).
- Name and unit on every axis: the tool takes them from the table.

## 7 Simulation and real experiments

**Simulation, also record:** time step, solver, simulator version, number of poses, seeds, controller gains, what is switched off (friction, collisions, joint limits).

**Real robot, also record (put it into `settings`):**

| Group | Record |
|---|---|
| Object | robot and motor type, serial number, firmware, gear, changes made by hand |
| Sensors | type, serial number, range, date of calibration, sampling rate, filter |
| Conditions | supply voltage, room temperature, motor temperature at start, warm-up time |
| Load | mass measured on a scale, position on the tool |
| Procedure | order of the tests (random order is best), number of repeats, breaks |
| Events | everything unusual: noise, slip, restart. Also tests that you do **not** count, and why |

Save the sensor's **original** signal with time stamps. Filter only in the analysis.
Do not record names or other private data in the files; use a code for a person.

## 8 Limits of this system

- **Excel** shows at most 200,000 rows per table. A longer table is only in npz and CSV, and the workbook says so.
- **The same computer:** a second run gave the same raw data bit for bit in the three experiments we repeated (arm extensions, seven joints, and Isaac Sim with 1,030 stops). **Another computer or version** can differ in the last digits. Then use `compare` and look at the size of the difference.
- **SHA-256 finds a change, it does not prevent one.** Somebody who changes data *and* the manifest is not found. Only git history or an outside archive helps.
- **Right data does not mean right physics.** The record shows where a number comes from. It does not show that the model is true. For this we need a second simulator and real tests.
- **The clock** in the run name is the clock of the computer that ran it. Our Isaac computer is in another time zone; `settings.json` has the time with its zone.
- **A simulator without the report packages** still records everything. Make the reports afterwards with `report`.
- Not every tool uses it yet, see section 9.

## 9 State and next steps

| Experiment | Recorded | Rows of raw data |
|---|---|---|
| Arm extensions (motor place, spring, walls) | yes | about 70,000 |
| Seven joints, free elbow | yes | about 8,800 |
| Shoulder spring | yes | about 16,700 |
| Elbow linkage | yes | about 22,000 |
| Isaac Sim, MuJoCo, equations | yes | about 1,000 |
| The search (NSGA-II), three arms, robustness, stop maps | **not yet** | |
| Benchmark card in the web studio | **not yet** (it keeps its own reports with date and commit) | |

1. Commit the scripts. As long as they are not in git, only the copies in `code/` show the version.
2. Record the search again: it is the base of the talk.
3. Move the other old files when they are used again. Until then `legacy.csv` marks them as *not traceable*. Do not use a new number from them in a paper.

## 10 Checklist

Before the run
- [ ] question and "wrong if ..." written down
- [ ] all settings in one place, units in the names
- [ ] seeds fixed, enough repeats

After the run
- [ ] `verify` says ok
- [ ] Excel and Python agree
- [ ] looked at the raw data, not only at the averages
- [ ] findings and limits written

Before you publish a number
- [ ] the run's name stands next to it
- [ ] `rerun` gives the same
- [ ] uncertainty given
- [ ] script and run committed
