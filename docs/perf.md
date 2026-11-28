# Perf baselines

Machine is an Apple M5 MacBook, release profile, Rust 1.96.0. Each row is the criterion mean and its 95 percent interval.

| Unit | Bench | Mean | Interval | Budget | Notes |
|---|---|---|---|---|---|
| E0 | `step_1000_free_bodies` | 8.66 µs | 8.65 to 8.67 µs | 0.1 ms | Load average 7.4 during the run. The owner measured 8.67 to 9.07 µs over three runs at load 4. About 8.7 ns per body per tick. |
