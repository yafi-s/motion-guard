# motion-guard

[![ci](https://github.com/yafi-s/motion-guard/actions/workflows/ci.yml/badge.svg)](https://github.com/yafi-s/motion-guard/actions/workflows/ci.yml)

**Continuous collision auditing for candidate motion trajectories, in C++20.**

A crossing can happen between two collision-free samples. Motion-guard checks
proposed trajectories against moving obstacles in continuous time, with agents as
oriented rectangles or discs, behind a space/time BVH. No dependencies.

- **Errs toward reporting.** The rectangle checker advances only as far as a proven
  motion bound allows. In 53,985 near-miss queries it missed no contact found by an
  independent oracle. Confirmed contacts were all within the stated tolerance; 15
  queries hit the step limit and were reported as contacts.
- **The footprint matters.** In synthetic traffic, 28.5% of enclosing-disc contacts
  between cars were false. Testing the exact rectangle at 10 Hz missed 3.9%.
- **The index pays off only at scale.** Auditing one candidate against 10,000 cars
  takes 22 µs at p50 (55 µs p99), against 615 µs for a box-filtered scan and 4.3 ms
  for all pairs. The 41 ms build needs about 67 candidates to repay. At 100 obstacles
  the index ties a scan or loses to it in dense traffic.

[Guarantee, proof and evidence](docs/RECTANGLES.md) · [Benchmarks](docs/BENCHMARKS.md)

Relevant to autonomy simulation, trajectory validation, and spatial indexing—the
engineering themes behind work at organizations such as Waymo. No affiliation or
use of proprietary data is implied. Built with AI assistance.

## Run

C++20 compiler, Make; no external dependencies.

```sh
make all test        # also: make sanitize, make double, make mutation
./build/experiment --scenario
./build/experiment --audit examples/obstacles.csv examples/candidates.csv
./build/experiment                          # disc index experiment
./build/rect_experiment accuracy            # rectangle vs disc vs sampling
python3 scripts/bench_rect.py               # wall-clock table, about 3 minutes
```

The scenario compares a straight crossing with a candidate that waits. The first
contacts the obstacle at about 1.646 seconds; the second passes the model's checks.
The disc CSV interface accepts `id,radius_m,time_s,x_m,y_m` rows. Each track must cover
the same complete horizon, starting at zero, with strictly increasing sample times.
Candidate rows may be grouped by ID; output is one JSON object per candidate.

```mermaid
flowchart LR
    Obstacles[Predicted obstacle tracks] --> Index[Immutable swept-volume BVH]
    Candidates[Candidate trajectories] --> Broad[Space and time overlap query]
    Index --> Broad
    Broad --> Narrow[Disc quadratic or rectangle conservative advancement]
    Narrow --> Report[Contact intervals and model acceptance]
```

## Design choices

| Problem | Mechanism |
| --- | --- |
| Collisions between samples, discs | Quadratic contact intervals over overlapping segment times |
| Collisions between samples, rotating rectangles | Conservative advancement along separating axes |
| Large obstacle sets | Swept spatial bounds plus time intervals in a median-split BVH |
| Touching broad-phase bounds | Boxes padded beyond narrow-phase rounding, inclusive comparisons |
| Nearly cancelling roots | Stable roots, discriminant from the perpendicular miss distance |
| Differing prediction timestamps | Interpolate each segment onto its common overlap interval |
| Reproducible reports | Sort by contact time, obstacle ID, and segment ordinals |

[Geometry and model contract](docs/DESIGN.md) · [Benchmarks](docs/BENCHMARKS.md)
· [Tests](tests) · [Review guide](docs/REVIEW.md)

## Model boundaries

This is an offline geometry and evaluation library, not a vehicle controller or a
safety certification system. Prediction error, tire dynamics, road rules, articulated
bodies, and uncertain agent behavior are outside the model. Speed and acceleration
limits apply to disc candidates only. Piecewise-linear trajectories have velocity
jumps; the acceleration metric is a sampled proxy, not a physical acceleration
guarantee. Floating-point calculations are not formally verified predicates.

Benchmark scenes are synthetic. The only recorded data is a fixed 12-scenario
Argoverse 2 subset; no performance on Waymo Open Dataset is claimed. Waymo's
[collision avoidance testing research](https://waymo.com/research/collision-avoidance-testing-of-the-waymo-automated/)
provides context for why scenario evaluation matters; this project does not
implement or reproduce that methodology.

MIT licensed. Companion mobility project: [fleet-match](https://github.com/yafi-s/fleet-match).

## Public trajectory evaluation

On the Argoverse 2 subset, fixed-radius discs report 57 contacting actor pairs.
Rectangles of assumed size report 7, three of which the discs missed. [Design,
commands, measured outcomes, and limits](docs/REAL_TRAJECTORIES.md).
[Dataset and derived-artifact terms](DATA_LICENSE.md).
