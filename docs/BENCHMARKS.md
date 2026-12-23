# Benchmarks

## Wall-clock per audited candidate

Microseconds to audit one candidate rectangle over a 5 s horizon (11 samples each)
against N moving cars, tolerance 1 mm. Median over five runs in fresh processes, with
the p50 range in parentheses, then p99. Each run times 1,000 candidates (100 in the
pile). "All pairs" and "box scan" walk tracks in time order, so neither pays for
segments that never coexist; "box scan" rejects by swept box first. All three must
return identical contacts.

| Scene | Obstacles | Build µs | All pairs p50 / p99 µs | Box scan p50 / p99 µs | BVH p50 / p99 µs | Candidates to repay build |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| sparse | 100 | 393 (302–404) | 45.2 (43.9–77.5) / 82.2 | 6.52 (6.22–9.4) / 16.1 | 3.27 (3.23–4.35) / 8.74 | 125 |
| sparse | 1000 | 3,735 (3,529–4,893) | 432 (427–641) / 506 | 48.2 (46.3–73.3) / 76.9 | 4.38 (4.32–5.37) / 11 | 84 |
| sparse | 10000 | 45,532 (40,242–56,766) | 4,294 (4,275–7,261) / 6,039 | 581 (551–782) / 811 | 5.7 (5.24–6.6) / 23.1 | 79 |
| busy | 100 | 265 (234–361) | 49.4 (48.5–82.6) / 79 | 11.6 (11.1–16.8) / 26.6 | 11.1 (10.5–13.8) / 26.1 | 417 |
| busy | 1000 | 3,373 (3,189–4,613) | 442 (437–700) / 719 | 58.9 (56.1–60.8) / 95.8 | 16.1 (15.5–17) / 35.3 | 76 |
| busy | 10000 | 41,290 (37,885–57,216) | 4,304 (4,294–7,313) / 7,330 | 615 (580–806) / 914 | 22.3 (20.7–27) / 54.8 | 67 |
| gridlock | 100 | 233 (226–337) | 55.2 (53.1–92.8) / 85.6 | 17.7 (16.7–24.8) / 35.9 | 19.8 (18.5–25.9) / 44.2 | never |
| gridlock | 1000 | 3,286 (2,958–3,868) | 463 (455–502) / 632 | 80.7 (75.8–117) / 129 | 46.3 (44.1–64.8) / 98.8 | 95 |
| gridlock | 10000 | 40,694 (38,030–54,389) | 4,494 (4,333–6,887) / 7,907 | 634 (614–833) / 966 | 73.9 (65.9–93) / 135 | 72 |
| pile | 100 | 280 (255–399) | 179 (176–271) / 232 | 165 (162–267) / 232 | 324 (319–438) / 354 | never |
| pile | 1000 | 3,384 (3,168–4,441) | 2,042 (1,977–2,904) / 2,275 | 1,909 (1,888–2,805) / 2,316 | 3,679 (3,513–4,972) / 4,796 | never |
| pile | 10000 | 38,401 (36,949–51,782) | 21,883 (21,647–29,338) / 27,267 | 20,863 (20,643–21,322) / 25,627 | 47,430 (46,779–54,863) / 54,551 | never |

Scenes: sparse 10, busy 100 and gridlock 400 cars per hectare; in the pile every car
is parked within the same square meter. Synthetic, constant speed and yaw rate.

What this shows:

- **The box test, not the tree, removes narrow-phase work.** Box scan and BVH run
  exactly the same narrow checks (20 per candidate in the busy 10,000-car scene,
  against 100,000 for all pairs). The tree only avoids testing boxes one by one.
- **At 100 obstacles the tree is barely worth building.** It ties a linear scan in
  busy traffic and loses in gridlock.
- **At 10,000 it is worth it, if reused.** Busy: 22 µs against 615 µs at p50, but the
  41 ms build is repaid only after about 67 candidates.
- **When everything overlaps it costs about twice a scan.** Every pair survives, so
  the traversal is wasted and contacts arrive unsorted.

Recorded 2026-12-23 on a shared 4-vCPU Intel Xeon 2.10 GHz VM, Linux, GCC 13.3, `-O3`,
under a lock that kept other benchmark jobs out. No pinning; parts of two runs were up
to 1.7 times slower than the rest, which is most of the spread. The scans are scalar; a SIMD box
scan would move the crossover further up. Raw: [rect-perf.jsonl](benchmarks/rect-perf.jsonl).
Reproduce with `make all && python3 scripts/bench_rect.py --output build/perf.jsonl`.

## Disc index experiment (original)

Raw output: [local.jsonl](benchmarks/local.jsonl).

Recorded on 2026-09-04 America/Chicago (2026-09-05 UTC), Apple M2, macOS 26.5.2,
Apple Clang 14.0.3, `-O3 -std=c++20`. One uncontrolled desktop run, no CPU pinning
or statistical repetitions. Reproduce with `make all && ./build/experiment`.

A fixed-seed synthetic world contains 10,000 moving obstacles, two segments each,
and 500 candidate trajectories. A single immutable BVH is built and reused.
Every query is compared with a scan of all obstacle segments using the same
continuous narrow phase. Complete sorted contact records must match.

| Mode | Build ms | Query ms, all 500 | Narrow-phase checks | Contact pairs |
| --- | ---: | ---: | ---: | ---: |
| All pairs | 22.3526 | 52.8548 | 10,000,000 | 566 |
| BVH | 22.3526 | 0.421667 | 2,320 | 566 |

Build time is reported once by the harness and repeated in both records for
context; the brute-force baseline does not need the index. Query time excludes
construction. The baseline saves reference result vectors while the indexed loop
checks its results against those vectors, so timed bookkeeping is not identical.
The work-count reduction comes from rejecting boxes, and a linear box scan would
achieve the same count; see above for what the tree adds. Spatial distribution and overlap
density strongly affect pruning; a dense world can approach all-pairs behavior.

The all-pairs comparison tests broad-phase completeness, not independent narrow-
phase correctness. A separate 100,000-case randomized closest-distance oracle
and analytical edge cases cover the contact predicate. An additional 250,000
obstacle/query comparison corpus exercises index completeness on smaller worlds.
Contacts are per segment pair, not unique collision events. Shared knots can
produce more than one report for the same physical contact.

The corpus is generated, not recorded driving data. The model assumes disc shapes
and piecewise-linear predicted centers. These timings do not establish vehicle
safety, real-time deadlines, or performance on a production autonomy stack.
