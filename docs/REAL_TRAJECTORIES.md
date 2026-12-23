# Public trajectory qualification

`evaluation/scenarios.py` audits a fixed 12-scenario Argoverse 2 subset: the first
six parquet objects by lexicographic listing from each official train and
validation split. The train and validation sources remain separate. There is no
learned model, preprocessing fit, gap filling, or extrapolation. Each source is
sliced into observed frames 0–49 and future frames 50–109 for retrospective audits.
Only tracks with every frame in that slice are admitted; exclusions are counted.

Run with Python 3.12, NumPy, pandas, and pyarrow:

```sh
make all test
python evaluation/download_subset.py
python -m unittest discover -s evaluation -v
python evaluation/scenarios.py --binary build/scenario_eval
```

On Windows, run `./scripts/build_windows.ps1` with Visual Studio C++ and the
Windows SDK installed, then use `--binary build/scenario_eval.exe`. The script
accepts `-VcRoot` and `-SdkVersion` when installation paths differ. CMake also
supports a configured compiler environment. The local validation used MSVC
`/std:c++20 /O2 /EHsc /W4`. The raw public
parquet files are available in this isolated checkout's `data/` directory but
excluded from Git. Their exact public URLs, sizes, modification times, and SHA-256
hashes are in `docs/evidence/argoverse/manifest.json`; fetching those 12 URLs
reconstructs this subset without an account. Total data size is under 3 MB.
The CI evaluator step uses synthetic fixtures only and downloads no data. The
manifest's source hashes describe the code at commit `dff5712`, which produced this
evidence; the headers have changed since.

Every trial compares BVH output to the same implementation's brute-force audit,
including exact contact intervals and segment identities. A separate NumPy
closest-approach evaluator checks the set of contacting actor pairs independently
of the C++ quadratic-root calculation. Sampling at 0.1 s and 1 s supplies two
baselines. Margins of 0, 0.5, and 1 m exercise fixed uncertainty envelopes; three
timing repetitions per slice/margin produce 216 trials. They are still only 12
independent scenarios, with six in validation. A separate synthetic stress case
puts all 64 tracks on overlapping segments: all 4,032 directed narrow checks
survive, demonstrating the dense worst case rather than hiding a regression.

At zero added margin, the six validation scenarios produce 12 phase slices and
193 actor queries. Both C++ paths and the independent evaluator agree on 29
contacting actor pairs under the chosen disc model. The 1 s sampled baseline
misses five of these; the 0.1 s sampled baseline misses none in this subset. The
BVH performs 8,786 narrow checks. The recorded brute-force count, 11,719,174, is a
weak baseline: it includes every pair of segments, and 98% of those never coexist in
time. Only 210,606 pairs overlap in time, which is the fair comparison. Counts are
from one repetition, not multiplied by timing repetitions. The raw JSONL retains
per-track counts, phase, actor type, exclusions, density, speed, and timings.
Actor-pair counts are per phase slice; a pair present in both observed and future
phases can contribute twice to the aggregate.
Missed-pair replays contain source actor IDs, interval points, radii, and margins.

## Rectangles versus discs

`python evaluation/rectangles.py` reruns the same 12 files, slices and exclusions
with the recorded heading and assumed footprints (vehicle 4.5 × 1.9 m, bus
12 × 2.6 m, pedestrian 0.6 × 0.6 m; the dataset has no dimensions). Zero margin,
2,792 actor pairs:

| Split | Rectangle contacts | Fixed-radius disc contacts (above) | False / missed by it | Enclosing-disc contacts | False |
| --- | ---: | ---: | ---: | ---: | ---: |
| Train | 1 | 28 | 27 / 0 | 38 | 37 |
| Validation | 6 | 29 | 26 / 3 | 68 | 62 |

Most of the disc contacts reported above are therefore artifacts of the disc, and
the 2 m vehicle radius is not even conservative: it is shorter than the car's
2.44 m half-diagonal and missed three of the six rectangle contacts. A dense
separating-axis test in NumPy, sharing no code with the C++ checker, found the same
seven contacts and no others. 1 s sampling missed three of the six in validation;
0.5 s and 0.1 s sampling missed none. Seven contacts in 12 scenarios are too few for
a rate, and overlaps between recorded tracks at assumed sizes are not crashes.
Raw: [rectangles.json](evidence/argoverse/rectangles.json).

## Scope

Radii are fixed approximations (for example 2 m for a vehicle, 0.4 m for a
pedestrian), not fitted or labeled physical dimensions. Recorded centroids are
interpolated linearly. These are disc overlaps on retrospectively known paths,
not ground-truth vehicle collisions or missed real crashes. This does not
measure motion forecasting, learned planning, closed-loop control, calibrated
uncertainty, or safety improvement. The lexicographic subset is small and
unrepresentative. Use `DATA_LICENSE.md` for data and derived-artifact terms.
