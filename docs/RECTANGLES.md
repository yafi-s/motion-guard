# Oriented-rectangle footprints

A 4.5 × 1.9 m car is a poor disc. The disc that encloses it reaches 1.5 m past each
door, so it "collides" with traffic in the next lane. `rect.hpp` checks rectangles
whose center moves linearly and whose heading turns at a constant rate, by the
shortest arc, between samples.

```cpp
#include "motion_guard/rect.hpp"
using namespace motion_guard;

RectTrack parked{7, 4.5, 1.9, {{0, {20, 0}, 1.57}, {4, {20, 0}, 1.57}}}; // id, length, width, poses
RectTrack ego{1, 4.5, 1.9, {{0, {0, 0}, 0}, {4, {40, 0}, 0}}};           // pose: time, center, heading
RectWorld world(4, {parked});
RectAudit audit = world.audit(ego, {.margin = 0.3}); // contacts sorted by first time
```

## Contract

For a segment pair, margin `m` and tolerance `e` (default 1 mm, 10 µm to 1 m):

- If the rectangles ever come within `m`, a contact is returned. **No false negatives.**
- A resolved contact means they are within `m + e` at the reported time, and were
  farther apart than `m` at every earlier instant of the pair.
- If 4,096 steps do not settle a pair, it is returned as a contact with
  `resolved = false`. This happened in 15 of 53,985 adversarial queries and in none
  of the traffic experiments. The index may cull an unresolved pair that the
  all-pairs scan reports, because disjoint boxes already prove it clear.

This is a property of the motion model in floating point with an error budget, not
machine-checked, and not a statement about vehicles.

## Why advancing is safe

Work in `s ∈ [0,1]`, the fraction of the shared time interval, with B's center at
`c(s) = c0 + D s` relative to A. For **any** fixed unit axis `n`, the gap

`g(s) = n·c(s) − hA(n, s) − hB(n, s)`

is a lower bound on the distance between the rectangles, where `h` is how far a
rectangle extends along `n`. Over a further `δ`:

- `n·c` falls by at most `max(0, −n·D) δ`;
- `h(n)` is a maximum over corners at radius `ρ` (the half-diagonal), each moving no
  faster than `ρ|Δθ|`, so it grows by at most `ρ|Δθ| δ`.

So the rectangles stay more than `m` apart for `δ < (g − m) / (max(0, −n·D) + ρA|ΔθA| + ρB|ΔθB|)`.
Step that far, pick a new axis, repeat. Once `g ≤ m + e`, report contact.

Two consequences. The proof holds for any `n`, so a bug in choosing the closest
features can cost steps or precision but cannot hide a contact. And the translation
term is directional: a car passing in the next lane has `n·D ≈ 0` and clears in a
few steps, where a bound on total speed would creep.

Bounding discs, inflated by `m + e`, first cut the interval to where contact is
possible at all.

**Rounding.** At the input limits (±10⁶ m, 100 m sides, |heading| ≤ 10⁴ rad) the
accumulated error in `g` is estimated below 10⁻⁸ m. Every step keeps 10⁻⁷ m in
reserve, and the smallest accepted tolerance is 100 times that.

**Half turns.** Headings 180° apart do not say which way the body rotated. Such
input is rejected rather than guessed.

## Evidence

`tests/oracle.hpp` includes nothing from the library: complex rotation, point/edge
distances in `long double`, 200 time samples with local refinement. For each random
pair it finds the minimum distance `d`, then the test queries margins of 0, just
above `d` (must be contact) and just below `d − e`. That makes nearly every case a
graze or a near miss. Eight regimes cover spin, adjacent lanes, zero relative
velocity, 1 µs segments, 9×10⁵ m offsets, 1 mm slivers and wrapped headings.

| Check | Result |
| --- | --- |
| 20,000 pairs, 53,985 queries | 0 false negatives, 0 contacts outside tolerance ([log](benchmarks/rect-oracle.txt)) |
| 40,000 hostile inputs (NaN, inf, denormals, raw bits) | Rejected, or audited with BVH = all pairs |
| 12 one-line mutations (`make mutation`) | All caught, including a rotation bound 5% too small |
| ASan + UBSan, and `long double` narrowed to `double` | Pass (`make sanitize`, `make double`) |

The oracle samples time, so it can miss a dip between samples; it cannot invent one.

### Does the footprint change the answer?

`./build/rect_experiment accuracy`: 1,000 candidate cars against 400 obstacles in a
200 m square for 5 s, five seeds, constant speed and yaw rate. Synthetic; vehicles
ignore each other. Percentages are pooled, with the range over seeds.

| Obstacle | Contacts | Enclosing-disc contacts that are false | Missed at 10 Hz | Missed at 2 Hz |
| --- | ---: | ---: | ---: | ---: |
| Car 4.5 × 1.9 m | 21,361 | 28.5% (27.7–29.4) | 3.9% (3.6–4.2) | 25.9% (25.4–26.3) |
| Truck 12 × 2.6 m | 36,429 | 34.9% (34.6–35.2) | 2.2% (1.8–2.5) | 14.0% (13.8–14.3) |
| Pedestrian 0.6 × 0.6 m | 7,938 | 48.3% (47.7–49.4) | 2.1% (1.8–2.9) | 25.9% (24.5–27.7) |

Sampling runs the same exact footprint test at fixed instants. What it misses at
10 Hz are brief corner clips; a sampler that inflates footprints by its worst-case
motion would catch them, and pay in false positives. At 50 Hz it still missed 0.9%
of car contacts. Raw: [rect-accuracy.jsonl](benchmarks/rect-accuracy.jsonl).

On recorded Argoverse tracks the footprint matters more; see
[REAL_TRAJECTORIES.md](REAL_TRAJECTORIES.md#rectangles-versus-discs).

## Limits

Two rectangles, one per agent; no trailers, no offset between pose and center (move
rear-axle poses to the center first), no uncertainty beyond a fixed margin. Contacts
are per segment pair and carry a first time, not an exit time.
