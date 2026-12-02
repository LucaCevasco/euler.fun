# Perf baselines

Machine is an Apple M5 MacBook, release profile, Rust 1.96.0. Each row is the criterion mean and its 95 percent interval.

| Unit | Bench | Mean | Interval | Budget | Notes |
|---|---|---|---|---|---|
| E0 | `step_1000_free_bodies` | 8.66 µs | 8.65 to 8.67 µs | 0.1 ms | Load average 7.4 during the run. The owner measured 8.67 to 9.07 µs over three runs at load 4. About 8.7 ns per body per tick. |
| E1 | free bodies, 1 substep, no overlapping AABBs | 14.75 µs median of 5 interleaved rounds | 14.71 to 14.82 µs | 0.1 ms | 1.70 times E0. Integration is 62 percent of the profile as in E0, and the broad phase is the other 38 percent. |
| E1 | `crowd_1000`, settled pile, 10 substeps of 1 iteration | 3.33 ms median of 8 rounds | 3.32 to 3.41 ms | 4 ms | About 2,400 contacts. The root's crowd example run averaged 2.89 ms per tick over 10 s, fall included. |
| E2 | `crowd_1000` | 3.517 ms median of 8 interleaved rounds | 3.499 to 3.570 ms | E1 plus 5 percent | E1 measured 3.365 ms in the same rounds, so E2 is 4.5 percent slower. Both read 3.52 ms with `codegen-units = 1`, so the gap is codegen partitioning, not code. |
| E2 | sandbox frame interval, 1000 spheres | 8.61 ms p95 | | 16.7 ms | 120 Hz display. Frame work p95 is 4.13 ms. |
| E3 | `crowd_1000` | 3.469 ms median of 5 interleaved rounds | 3.459 to 3.480 ms | E2 plus 5 percent | 61c144e measured 3.462 ms (3.435 to 3.513 ms) in the same rounds, so E3 is 0.19 percent slower, inside the noise. |
| E3 | `scene_load`, `assets/scenes/crowd.json` | 0.945 ms median of 5 rounds | 0.940 to 0.952 ms | 50 ms | Reads, parses, validates, and builds 1005 bodies from a 294 KB file. |
| E3 | sandbox frame interval, 1000 spheres | 8.61 ms p95 | | 16.7 ms | Frame work p95 is 4.36 ms. |
| E4 | `crowd_1000` | 3.619 ms median of 3 interleaved rounds | 3.600 to 3.648 ms | E3 plus 5 percent | b4d0b88 measured 3.479 ms in the same rounds, so E4 is 4.0 percent slower. The first E4 round read 3.28 ms before a commit the crowd never runs, so most of the gap is codegen partitioning. |
| E4 | `cloth_80`, 80 by 80 cloth under a resting sphere, edge pins | 2.956 ms median of 3 rounds | 2.937 to 2.986 ms | 4 ms | 2.43 ms at 33b97de and 2.94 ms with one codegen unit at head. The live sandbox tick averages 3.55 ms. |
| E4 | sandbox frame interval, 80 by 80 cloth | 8.55 ms p95 | | 16.7 ms | |
