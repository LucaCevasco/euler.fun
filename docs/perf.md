# Perf baselines

Machine is an Apple M5 MacBook, release profile, Rust 1.96.0. Each row is the criterion mean and its 95 percent interval.

| Unit | Bench | Mean | Interval | Budget | Notes |
|---|---|---|---|---|---|
| E0 | `step_1000_free_bodies` | 8.66 µs | 8.65 to 8.67 µs | 0.1 ms | Load average 7.4 during the run. The owner measured 8.67 to 9.07 µs over three runs at load 4. About 8.7 ns per body per tick. |
| E1 | free bodies, 1 substep, no overlapping AABBs | 14.75 µs median of 5 interleaved rounds | 14.71 to 14.82 µs | 0.1 ms | 1.70 times E0. Integration is 62 percent of the profile as in E0, and the broad phase is the other 38 percent. |
| E1 | `crowd_1000`, settled pile, 10 substeps of 1 iteration | 3.33 ms median of 8 rounds | 3.32 to 3.41 ms | 4 ms | About 2,400 contacts. The root's crowd example run averaged 2.89 ms per tick over 10 s, fall included. |
