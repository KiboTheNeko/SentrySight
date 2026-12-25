# SentrySight simulation results

Average over the seeds of each scenario; the worst single flight is in brackets for time in beam.

| scenario | flights | in beam % | error p95 deg | signal mean dBm | signal p5 dBm | link ok % | lag ms | delay error ms | back in beam mean s | longest s | in beam during cut % | after cut s | large turns | lost steps |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| mission | 3/3 | 99.3 (98.3) | 1.49 | -33.1 | -42.6 | 100.0 | 29 | 38 | 0.51 | 0.62 |  |  | 2 | 0 |
| orbit | 3/3 | 95.1 (94.1) | 3.63 | -34.9 | -40.8 | 100.0 | 22 | 28 | 1.24 | 1.50 |  |  | 7 | 0 |
| overhead | 3/3 | 97.3 (96.9) | 2.33 | -33.1 | -38.6 | 100.0 | 23 | 23 | 0.91 | 1.50 |  |  | 10 | 0 |
| link_cut | 3/3 | 95.1 (94.5) | 3.51 | -34.5 | -39.8 | 100.0 | 36 | 34 | 1.28 | 1.48 | 93.0 | 0.27 | 6 | 0 |
| windy_roof | 3/3 | 99.3 (98.5) | 1.79 | -33.0 | -41.4 | 100.0 | 33 | 36 | 0.47 | 0.70 |  |  | 2 | 23 |
| slow_link | 3/3 | 98.8 (98.2) | 2.29 | -33.2 | -42.5 | 100.0 | 75 | 84 | 0.71 | 0.92 |  |  | 4 | 0 |
| plain_gps | 3/3 | 94.0 (90.7) | 4.28 | -33.6 | -42.4 | 100.0 | 33 | 50 | 1.56 | 2.08 |  |  | 3 | 0 |
| long_range | 3/3 | 99.4 (98.3) | 1.59 | -46.3 | -58.8 | 100.0 | 36 | 41 | 0.87 | 0.87 |  |  | 1 | 0 |

## The drive alone: one jump of the target

| axis | jump | 90 % of the way | within 0.5 deg |
|---|---|---|---|
| pan | 5 deg | 0.30 s | 0.30 s |
| tilt | 5 deg | 0.25 s | 0.25 s |
| pan | 30 deg | 0.85 s | 0.95 s |
| tilt | 30 deg | 0.55 s | 0.65 s |
| pan | 90 deg | 1.65 s | 2.00 s |
| tilt | 60 deg | 0.75 s | 0.90 s |
