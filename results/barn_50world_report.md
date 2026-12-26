# BARN 50-world sweep report

**environment=SIMULATION**. Gazebo/BARN numbers, not hardware.

- engine_commit: `70b0d17f975666e3e06c91a895cb0434743889b6` (`v1.5.0`)
- Vendored package: `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller` (fixed-plant `0.50 m/s` Clearpath Jackal)
- BARN stock `localization.yaml` and `BARN_runner.launch.py` were not modified
- Worlds: `range(0, 300, 6)` — every 6th world, 10 per difficulty quintile
- World list: `0, 6, 12, 18, 24, 30, 36, 42, 48, 54, 60, 66, 72, 78, 84, 90, 96, 102, 108, 114, 120, 126, 132, 138, 144, 150, 156, 162, 168, 174, 180, 186, 192, 198, 204, 210, 216, 222, 228, 234, 240, 246, 252, 258, 264, 270, 276, 282, 288, 294`
- Controllers: `autotunempc`, `mppi`, `rpp` (150 sequential trials)
- CPU metric: exact `controller_server` utilization from `proc.cpu_times()` `((user+system)_end - (user+system)_start) / wall_dt * 100`
- Official BARN score: `1_success * optimal_time / clip(actual_time, 2*optimal_time, 8*optimal_time)` with `optimal_time = path_length / 2`, as printed by BARN `Navigation metric`
- Bring-up flake retries recorded: 5; flake-exhausted pairs: 0

## Tune 1 config

| Parameter | Value |
|---|---|
| R | `diag(0.08, 0.15)` |
| Rd | `diag(0.10, 0.20)` |
| curvature_rd_boost | `1.8` |
| max_spot_turn_radps | `0.6` |
| inscribed_radius_m | `0.216` |
| enable_corridor_hysteresis | `True` |

## Reproduction

```bash
python3 runners/run_barn_50world.py
```

Resume is automatic: completed `(world, controller)` pairs with a valid BARN status (`succeeded` / `collided` / `timeout`) are skipped.

BARN pose logs are 1 Hz. A `Success=True` trial can show a last-logged distance slightly above `1.0 m` because success is determined by the BARN runner status (goal distance `<= 1.0 m` in sim), not by the last 1 Hz pose sample.

## Head-to-head (`environment=SIMULATION`)

| Controller | Success | Collisions | Timeouts | Succeeded Mean/Med (s) | All-Trial Mean/Med (s) | Mean BARN score | Solve ms mean/p95/max | ACADOS_MINSTEP | CPU % |
|---|---:|---:|---:|---:|---:|---:|---|---:|---:|
| autotunempc | 42/50 | 1 | 7 | 37.21 / 33.61 | 45.71 / 34.01 | 0.1451 | 1.747/3.798/13.209 | 0 | 13.06 |
| mppi | 39/50 | 0 | 11 | 45.14 / 42.82 | 57.21 / 50.19 | 0.1163 | n/a | n/a | 16.28 |
| rpp | 43/50 | 0 | 7 | 32.48 / 28.89 | 41.94 / 29.54 | 0.1603 | n/a | n/a | 11.03 |

`Succeeded Mean/Med (s)` aggregates strictly over `succeeded` trials; `All-Trial Mean/Med (s)` includes `100 s` timeouts and collisions at the recorded BARN completion time. Stock Nav2 RPP leads static BARN completion (`43/50 = 86.0%` vs `42/50 = 84.0%` AutoTuneMPC and `39/50 = 78.0%` MPPI). Solve times are AutoTuneMPC `/mpc/health` samples; MPPI and RPP do not publish that topic.

## Difficulty quintiles (`environment=SIMULATION`)

| Quintile | Controller | Success | Collisions | Timeouts | Succeeded Mean s | All-Trial Mean s | Mean BARN score | CPU % |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 0-59 | autotunempc | 9/10 | 0 | 1 | 38.02 | 44.22 | 0.1439 | 14.19 |
| 0-59 | mppi | 7/10 | 0 | 3 | 50.33 | 65.23 | 0.0968 | 16.34 |
| 0-59 | rpp | 9/10 | 0 | 1 | 31.65 | 38.49 | 0.1704 | 11.96 |
| 60-119 | autotunempc | 9/10 | 0 | 1 | 32.41 | 39.17 | 0.1575 | 13.45 |
| 60-119 | mppi | 9/10 | 0 | 1 | 32.93 | 39.64 | 0.1594 | 15.89 |
| 60-119 | rpp | 10/10 | 0 | 0 | 30.26 | 30.26 | 0.1922 | 11.47 |
| 120-179 | autotunempc | 9/10 | 0 | 1 | 32.70 | 39.43 | 0.1578 | 12.22 |
| 120-179 | mppi | 8/10 | 0 | 2 | 47.92 | 58.34 | 0.1079 | 16.55 |
| 120-179 | rpp | 10/10 | 0 | 0 | 34.51 | 34.51 | 0.1790 | 10.39 |
| 180-239 | autotunempc | 9/10 | 0 | 1 | 38.57 | 44.71 | 0.1611 | 12.19 |
| 180-239 | mppi | 9/10 | 0 | 1 | 44.37 | 49.93 | 0.1262 | 15.30 |
| 180-239 | rpp | 8/10 | 0 | 2 | 32.84 | 46.27 | 0.1503 | 10.09 |
| 240-299 | autotunempc | 6/10 | 1 | 3 | 47.91 | 61.04 | 0.1051 | 13.27 |
| 240-299 | mppi | 6/10 | 0 | 4 | 54.87 | 72.92 | 0.0914 | 17.32 |
| 240-299 | rpp | 6/10 | 0 | 4 | 33.60 | 60.16 | 0.1095 | 11.23 |

## Per-world trials (`environment=SIMULATION`)

| World | Quintile | Controller | Success | Time s | BARN | Collisions | Timeout | CPU % | MINSTEP | Status |
|---:|---|---|---|---:|---:|---:|---|---:|---:|---|
| 0 | 0-59 | autotunempc | True | 43.633 | 0.1558 | 0 | False | 14.99 | 0 | succeeded |
| 0 | 0-59 | mppi | False | 100.010 | 0.0000 | 0 | True | 17.78 | 0 | timeout |
| 0 | 0-59 | rpp | True | 33.302 | 0.2041 | 0 | False | 12.68 | 0 | succeeded |
| 6 | 0-59 | autotunempc | True | 31.471 | 0.1986 | 0 | False | 15.20 | 0 | succeeded |
| 6 | 0-59 | mppi | False | 100.011 | 0.0000 | 0 | True | 18.42 | 0 | timeout |
| 6 | 0-59 | rpp | True | 30.604 | 0.2042 | 0 | False | 12.84 | 0 | succeeded |
| 12 | 0-59 | autotunempc | True | 39.540 | 0.1484 | 0 | False | 13.73 | 0 | succeeded |
| 12 | 0-59 | mppi | True | 68.460 | 0.1250 | 0 | False | 16.61 | 0 | succeeded |
| 12 | 0-59 | rpp | True | 29.318 | 0.2002 | 0 | False | 11.72 | 0 | succeeded |
| 18 | 0-59 | autotunempc | True | 31.888 | 0.1819 | 0 | False | 15.12 | 0 | succeeded |
| 18 | 0-59 | mppi | True | 32.141 | 0.1804 | 0 | False | 16.64 | 0 | succeeded |
| 18 | 0-59 | rpp | False | 100.009 | 0.0000 | 0 | True | 13.17 | 0 | timeout |
| 24 | 0-59 | autotunempc | True | 38.842 | 0.1598 | 0 | False | 12.67 | 0 | succeeded |
| 24 | 0-59 | mppi | True | 66.681 | 0.1250 | 0 | False | 14.94 | 0 | succeeded |
| 24 | 0-59 | rpp | True | 37.677 | 0.1647 | 0 | False | 10.64 | 0 | succeeded |
| 30 | 0-59 | autotunempc | True | 38.243 | 0.1549 | 0 | False | 13.13 | 0 | succeeded |
| 30 | 0-59 | mppi | True | 51.654 | 0.1250 | 0 | False | 15.52 | 0 | succeeded |
| 30 | 0-59 | rpp | True | 36.763 | 0.1611 | 0 | False | 10.81 | 0 | succeeded |
| 36 | 0-59 | autotunempc | True | 46.036 | 0.1250 | 0 | False | 15.72 | 0 | succeeded |
| 36 | 0-59 | mppi | True | 49.270 | 0.1250 | 0 | False | 16.42 | 0 | succeeded |
| 36 | 0-59 | rpp | True | 23.428 | 0.2248 | 0 | False | 11.87 | 0 | succeeded |
| 42 | 0-59 | autotunempc | True | 32.855 | 0.1726 | 0 | False | 15.28 | 0 | succeeded |
| 42 | 0-59 | mppi | False | 100.007 | 0.0000 | 0 | True | 14.28 | 0 | timeout |
| 42 | 0-59 | rpp | True | 29.169 | 0.1944 | 0 | False | 11.96 | 0 | succeeded |
| 48 | 0-59 | autotunempc | True | 39.670 | 0.1417 | 0 | False | 12.16 | 0 | succeeded |
| 48 | 0-59 | mppi | True | 34.521 | 0.1628 | 0 | False | 15.06 | 0 | succeeded |
| 48 | 0-59 | rpp | True | 28.891 | 0.1945 | 0 | False | 11.00 | 0 | succeeded |
| 54 | 0-59 | autotunempc | False | 100.005 | 0.0000 | 0 | True | 13.94 | 0 | timeout |
| 54 | 0-59 | mppi | True | 49.588 | 0.1250 | 0 | False | 17.70 | 0 | succeeded |
| 54 | 0-59 | rpp | True | 35.697 | 0.1563 | 0 | False | 12.94 | 0 | succeeded |
| 60 | 60-119 | autotunempc | True | 28.909 | 0.1892 | 0 | False | 13.98 | 0 | succeeded |
| 60 | 60-119 | mppi | True | 36.096 | 0.1515 | 0 | False | 16.28 | 0 | succeeded |
| 60 | 60-119 | rpp | True | 27.795 | 0.1968 | 0 | False | 12.31 | 0 | succeeded |
| 66 | 60-119 | autotunempc | True | 34.453 | 0.1549 | 0 | False | 13.21 | 0 | succeeded |
| 66 | 60-119 | mppi | False | 100.007 | 0.0000 | 0 | True | 16.04 | 0 | timeout |
| 66 | 60-119 | rpp | True | 33.760 | 0.1581 | 0 | False | 11.46 | 0 | succeeded |
| 72 | 60-119 | autotunempc | True | 34.033 | 0.1546 | 0 | False | 14.39 | 0 | succeeded |
| 72 | 60-119 | mppi | True | 27.621 | 0.1904 | 0 | False | 16.16 | 0 | succeeded |
| 72 | 60-119 | rpp | True | 26.598 | 0.1978 | 0 | False | 11.88 | 0 | succeeded |
| 78 | 60-119 | autotunempc | False | 100.002 | 0.0000 | 0 | True | 11.15 | 0 | timeout |
| 78 | 60-119 | mppi | True | 52.416 | 0.1250 | 0 | False | 13.77 | 0 | succeeded |
| 78 | 60-119 | rpp | True | 26.880 | 0.2426 | 0 | False | 9.88 | 0 | succeeded |
| 84 | 60-119 | autotunempc | True | 26.751 | 0.2019 | 0 | False | 13.41 | 0 | succeeded |
| 84 | 60-119 | mppi | True | 25.816 | 0.2092 | 0 | False | 15.90 | 0 | succeeded |
| 84 | 60-119 | rpp | True | 22.202 | 0.2433 | 0 | False | 12.09 | 0 | succeeded |
| 90 | 60-119 | autotunempc | True | 24.863 | 0.2235 | 0 | False | 13.63 | 0 | succeeded |
| 90 | 60-119 | mppi | True | 36.547 | 0.1521 | 0 | False | 16.76 | 0 | succeeded |
| 90 | 60-119 | rpp | True | 27.560 | 0.2017 | 0 | False | 12.63 | 0 | succeeded |
| 96 | 60-119 | autotunempc | True | 31.577 | 0.1749 | 0 | False | 12.54 | 0 | succeeded |
| 96 | 60-119 | mppi | True | 28.005 | 0.1972 | 0 | False | 14.43 | 0 | succeeded |
| 96 | 60-119 | rpp | True | 26.389 | 0.2093 | 0 | False | 10.12 | 0 | succeeded |
| 102 | 60-119 | autotunempc | True | 27.475 | 0.1934 | 0 | False | 13.04 | 0 | succeeded |
| 102 | 60-119 | mppi | True | 32.494 | 0.1635 | 0 | False | 16.24 | 0 | succeeded |
| 102 | 60-119 | rpp | True | 41.117 | 0.1292 | 0 | False | 10.92 | 0 | succeeded |
| 108 | 60-119 | autotunempc | True | 33.725 | 0.1581 | 0 | False | 15.59 | 0 | succeeded |
| 108 | 60-119 | mppi | True | 29.791 | 0.1790 | 0 | False | 17.56 | 0 | succeeded |
| 108 | 60-119 | rpp | True | 26.519 | 0.2010 | 0 | False | 12.09 | 0 | succeeded |
| 114 | 60-119 | autotunempc | True | 49.868 | 0.1250 | 0 | False | 13.55 | 0 | succeeded |
| 114 | 60-119 | mppi | True | 27.563 | 0.2261 | 0 | False | 15.75 | 0 | succeeded |
| 114 | 60-119 | rpp | True | 43.791 | 0.1423 | 0 | False | 11.34 | 0 | succeeded |
| 120 | 120-179 | autotunempc | True | 33.498 | 0.1709 | 0 | False | 10.84 | 0 | succeeded |
| 120 | 120-179 | mppi | False | 100.005 | 0.0000 | 0 | True | 14.15 | 0 | timeout |
| 120 | 120-179 | rpp | True | 45.905 | 0.1250 | 0 | False | 9.11 | 0 | succeeded |
| 126 | 120-179 | autotunempc | True | 32.398 | 0.1703 | 0 | False | 11.28 | 0 | succeeded |
| 126 | 120-179 | mppi | True | 28.032 | 0.1968 | 0 | False | 13.67 | 0 | succeeded |
| 126 | 120-179 | rpp | True | 27.534 | 0.2004 | 0 | False | 9.73 | 0 | succeeded |
| 132 | 120-179 | autotunempc | True | 32.100 | 0.1692 | 0 | False | 13.40 | 0 | succeeded |
| 132 | 120-179 | mppi | True | 67.486 | 0.1250 | 0 | False | 16.81 | 0 | succeeded |
| 132 | 120-179 | rpp | True | 25.722 | 0.2112 | 0 | False | 11.16 | 0 | succeeded |
| 138 | 120-179 | autotunempc | True | 45.117 | 0.1480 | 0 | False | 14.49 | 0 | succeeded |
| 138 | 120-179 | mppi | False | 100.008 | 0.0000 | 0 | True | 30.21 | 0 | timeout |
| 138 | 120-179 | rpp | True | 49.695 | 0.1344 | 0 | False | 11.54 | 0 | succeeded |
| 144 | 120-179 | autotunempc | True | 31.395 | 0.1750 | 0 | False | 13.02 | 0 | succeeded |
| 144 | 120-179 | mppi | True | 52.555 | 0.1250 | 0 | False | 15.18 | 0 | succeeded |
| 144 | 120-179 | rpp | True | 27.250 | 0.2017 | 0 | False | 10.91 | 0 | succeeded |
| 150 | 120-179 | autotunempc | True | 25.474 | 0.2139 | 0 | False | 12.56 | 0 | succeeded |
| 150 | 120-179 | mppi | True | 41.346 | 0.1318 | 0 | False | 15.79 | 0 | succeeded |
| 150 | 120-179 | rpp | True | 25.289 | 0.2155 | 0 | False | 10.39 | 0 | succeeded |
| 156 | 120-179 | autotunempc | False | 100.000 | 0.0000 | 0 | True | 12.85 | 0 | timeout |
| 156 | 120-179 | mppi | True | 45.966 | 0.1250 | 0 | False | 16.86 | 0 | succeeded |
| 156 | 120-179 | rpp | True | 29.026 | 0.1801 | 0 | False | 11.94 | 0 | succeeded |
| 162 | 120-179 | autotunempc | True | 29.956 | 0.1809 | 0 | False | 11.21 | 0 | succeeded |
| 162 | 120-179 | mppi | True | 51.206 | 0.1250 | 0 | False | 14.90 | 0 | succeeded |
| 162 | 120-179 | rpp | True | 25.928 | 0.2090 | 0 | False | 9.92 | 0 | succeeded |
| 168 | 120-179 | autotunempc | True | 30.393 | 0.1924 | 0 | False | 11.20 | 0 | succeeded |
| 168 | 120-179 | mppi | True | 53.947 | 0.1250 | 0 | False | 14.42 | 0 | succeeded |
| 168 | 120-179 | rpp | True | 60.203 | 0.1250 | 0 | False | 9.63 | 0 | succeeded |
| 174 | 120-179 | autotunempc | True | 33.944 | 0.1576 | 0 | False | 11.31 | 0 | succeeded |
| 174 | 120-179 | mppi | True | 42.817 | 0.1250 | 0 | False | 13.50 | 0 | succeeded |
| 174 | 120-179 | rpp | True | 28.523 | 0.1875 | 0 | False | 9.55 | 0 | succeeded |
| 180 | 180-239 | autotunempc | True | 36.407 | 0.1560 | 0 | False | 12.96 | 0 | succeeded |
| 180 | 180-239 | mppi | True | 40.979 | 0.1386 | 0 | False | 15.98 | 0 | succeeded |
| 180 | 180-239 | rpp | True | 28.471 | 0.1995 | 0 | False | 10.67 | 0 | succeeded |
| 186 | 180-239 | autotunempc | True | 78.870 | 0.1250 | 0 | False | 13.31 | 0 | succeeded |
| 186 | 180-239 | mppi | False | 100.000 | 0.0000 | 0 | True | 16.13 | 0 | timeout |
| 186 | 180-239 | rpp | True | 28.439 | 0.2087 | 0 | False | 10.79 | 0 | succeeded |
| 192 | 180-239 | autotunempc | True | 37.954 | 0.1464 | 0 | False | 11.61 | 0 | succeeded |
| 192 | 180-239 | mppi | True | 61.701 | 0.1250 | 0 | False | 15.58 | 0 | succeeded |
| 192 | 180-239 | rpp | True | 31.524 | 0.1762 | 0 | False | 9.03 | 0 | succeeded |
| 198 | 180-239 | autotunempc | True | 28.123 | 0.2010 | 0 | False | 14.17 | 0 | succeeded |
| 198 | 180-239 | mppi | True | 31.334 | 0.1804 | 0 | False | 16.61 | 0 | succeeded |
| 198 | 180-239 | rpp | False | 100.009 | 0.0000 | 0 | True | 11.38 | 0 | timeout |
| 204 | 180-239 | autotunempc | True | 27.593 | 0.2478 | 0 | False | 11.28 | 0 | succeeded |
| 204 | 180-239 | mppi | True | 40.636 | 0.1683 | 0 | False | 14.43 | 0 | succeeded |
| 204 | 180-239 | rpp | True | 26.343 | 0.2596 | 0 | False | 9.27 | 0 | succeeded |
| 210 | 180-239 | autotunempc | False | 100.003 | 0.0000 | 0 | True | 10.19 | 0 | timeout |
| 210 | 180-239 | mppi | True | 50.794 | 0.1250 | 0 | False | 13.55 | 0 | succeeded |
| 210 | 180-239 | rpp | True | 29.767 | 0.1772 | 0 | False | 9.30 | 0 | succeeded |
| 216 | 180-239 | autotunempc | True | 27.435 | 0.2039 | 0 | False | 12.95 | 0 | succeeded |
| 216 | 180-239 | mppi | True | 44.936 | 0.1250 | 0 | False | 15.10 | 0 | succeeded |
| 216 | 180-239 | rpp | True | 26.885 | 0.2080 | 0 | False | 10.42 | 0 | succeeded |
| 222 | 180-239 | autotunempc | True | 49.976 | 0.1250 | 0 | False | 11.88 | 0 | succeeded |
| 222 | 180-239 | mppi | True | 41.055 | 0.1348 | 0 | False | 14.91 | 0 | succeeded |
| 222 | 180-239 | rpp | True | 55.093 | 0.1250 | 0 | False | 9.59 | 0 | succeeded |
| 228 | 180-239 | autotunempc | True | 24.357 | 0.2577 | 0 | False | 12.54 | 0 | succeeded |
| 228 | 180-239 | mppi | True | 47.219 | 0.1329 | 0 | False | 16.23 | 0 | succeeded |
| 228 | 180-239 | rpp | False | 100.009 | 0.0000 | 0 | True | 10.72 | 0 | timeout |
| 234 | 180-239 | autotunempc | True | 36.372 | 0.1478 | 0 | False | 11.03 | 0 | succeeded |
| 234 | 180-239 | mppi | True | 40.674 | 0.1321 | 0 | False | 14.52 | 0 | succeeded |
| 234 | 180-239 | rpp | True | 36.198 | 0.1485 | 0 | False | 9.73 | 0 | succeeded |
| 240 | 240-299 | autotunempc | True | 95.217 | 0.1250 | 0 | False | 14.54 | 0 | succeeded |
| 240 | 240-299 | mppi | True | 26.026 | 0.2456 | 0 | False | 19.39 | 0 | succeeded |
| 240 | 240-299 | rpp | True | 25.655 | 0.2492 | 0 | False | 12.31 | 0 | succeeded |
| 246 | 240-299 | autotunempc | True | 24.910 | 0.2192 | 0 | False | 12.89 | 0 | succeeded |
| 246 | 240-299 | mppi | True | 59.146 | 0.1250 | 0 | False | 17.17 | 0 | succeeded |
| 246 | 240-299 | rpp | True | 39.448 | 0.1384 | 0 | False | 10.94 | 0 | succeeded |
| 252 | 240-299 | autotunempc | True | 33.980 | 0.1513 | 0 | False | 14.42 | 0 | succeeded |
| 252 | 240-299 | mppi | False | 100.012 | 0.0000 | 0 | True | 18.41 | 0 | timeout |
| 252 | 240-299 | rpp | True | 28.822 | 0.1784 | 0 | False | 11.91 | 0 | succeeded |
| 258 | 240-299 | autotunempc | True | 25.237 | 0.2685 | 0 | False | 14.38 | 0 | succeeded |
| 258 | 240-299 | mppi | True | 40.251 | 0.1684 | 0 | False | 18.67 | 0 | succeeded |
| 258 | 240-299 | rpp | False | 100.014 | 0.0000 | 0 | True | 11.11 | 0 | timeout |
| 264 | 240-299 | autotunempc | False | 22.935 | 0.0000 | 1 | False | 14.03 | 0 | collided |
| 264 | 240-299 | mppi | True | 85.633 | 0.1250 | 0 | False | 16.07 | 0 | succeeded |
| 264 | 240-299 | rpp | False | 100.002 | 0.0000 | 0 | True | 10.46 | 0 | timeout |
| 270 | 240-299 | autotunempc | True | 36.208 | 0.1617 | 0 | False | 14.04 | 0 | succeeded |
| 270 | 240-299 | mppi | True | 59.422 | 0.1250 | 0 | False | 17.15 | 0 | succeeded |
| 270 | 240-299 | rpp | True | 25.985 | 0.2253 | 0 | False | 11.97 | 0 | succeeded |
| 276 | 240-299 | autotunempc | False | 100.009 | 0.0000 | 0 | True | 10.88 | 0 | timeout |
| 276 | 240-299 | mppi | False | 100.001 | 0.0000 | 0 | True | 15.82 | 0 | timeout |
| 276 | 240-299 | rpp | True | 40.336 | 0.1562 | 0 | False | 10.25 | 0 | succeeded |
| 282 | 240-299 | autotunempc | False | 100.006 | 0.0000 | 0 | True | 11.57 | 0 | timeout |
| 282 | 240-299 | mppi | False | 100.013 | 0.0000 | 0 | True | 17.90 | 0 | timeout |
| 282 | 240-299 | rpp | True | 41.329 | 0.1478 | 0 | False | 10.97 | 0 | succeeded |
| 288 | 240-299 | autotunempc | False | 100.007 | 0.0000 | 0 | True | 12.67 | 0 | timeout |
| 288 | 240-299 | mppi | False | 100.005 | 0.0000 | 0 | True | 17.18 | 0 | timeout |
| 288 | 240-299 | rpp | False | 100.002 | 0.0000 | 0 | True | 11.51 | 0 | timeout |
| 294 | 240-299 | autotunempc | True | 71.882 | 0.1250 | 0 | False | 13.32 | 0 | succeeded |
| 294 | 240-299 | mppi | True | 58.732 | 0.1250 | 0 | False | 15.41 | 0 | succeeded |
| 294 | 240-299 | rpp | False | 100.003 | 0.0000 | 0 | True | 10.88 | 0 | timeout |

