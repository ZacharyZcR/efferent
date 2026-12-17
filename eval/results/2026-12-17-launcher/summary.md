Provider: `deepseek`, model: `deepseek-flash` (DeepSeek V4.1 Flash)

| kind | phase | success | invalid | hold ms p50 / p90 | replan ms p50 / p90 | model turn s p50 / p90 | still mm p50 / p90 | stale resends | aborted | trial wall s p50 / p90 |
|---|---|---|---|---|---|---|---|---|---|---|
| stop | pregrasp | 10/10 (100%) | 0 | 22 / 24 | – | 0.55 / 1.00 | 0.3 / 0.3 | 0 | 0 | 33 / 33 |
| stop | approach | 10/10 (100%) | 0 | 21 / 25 | – | 0.48 / 0.84 | 0.1 / 0.1 | 0 | 0 | 40 / 41 |
| stop | grasp | 10/10 (100%) | 0 | 21 / 23 | – | 0.60 / 0.83 | 0.1 / 0.1 | 0 | 0 | 46 / 46 |
| stop | lift | 10/10 (100%) | 0 | 21 / 25 | – | 0.60 / 0.89 | 4.5 / 4.8 | 0 | 0 | 55 / 56 |
| stop | **all** | 40/40 (100%) | 0 | 21 / 25 | – | 0.56 / 1.00 | 0.1 / 4.6 | 0 | 0 | 41 / 55 |
| cancel | pregrasp | 10/10 (100%) | 0 | 21 / 23 | – | 0.79 / 0.95 | 74.9 / 82.1 | 0 | 0 | 28 / 30 |
| cancel | approach | 10/10 (100%) | 0 | 21 / 26 | – | 0.89 / 1.15 | 126.4 / 131.0 | 0 | 0 | 42 / 43 |
| cancel | grasp | 10/10 (100%) | 0 | 22 / 28 | – | 1.35 / 1.62 | 0.1 / 0.1 | 0 | 0 | 52 / 54 |
| cancel | lift | 10/10 (100%) | 0 | 23 / 25 | – | 1.22 / 1.80 | 3.9 / 4.4 | 0 | 0 | 63 / 64 |
| cancel | **all** | 40/40 (100%) | 0 | 21 / 26 | – | 1.03 / 1.62 | 71.3 / 127.8 | 0 | 0 | 43 / 63 |
| redirect | pregrasp | 10/10 (100%) | 0 | 21 / 24 | 1223 / 1609 | 0.89 / 1.55 | 5.0 / 5.4 | 0 | 0 | 58 / 60 |
| redirect | approach | 10/10 (100%) | 0 | 22 / 35 | 1444 / 2352 | 0.93 / 1.17 | 2.4 / 7.0 | 0 | 0 | 68 / 69 |
| redirect | grasp | 10/10 (100%) | 0 | 21 / 27 | 892 / 1784 | 0.84 / 1.20 | 8.3 / 8.9 | 0 | 0 | 66 / 79 |
| redirect | lift | 7/10 (70%) | 0 | 23 / 25 | 1557 / 1929 | 1.24 / 1.70 | 3.2 / 4.4 | 0 | 0 | 88 / 92 |
| redirect | **all** | 37/40 (92%) | 0 | 22 / 26 | 1288 / 1929 | 0.94 / 1.62 | 3.9 / 8.6 | 0 | 0 | 66 / 88 |
| resume | pregrasp | 10/10 (100%) | 0 | 21 / 24 | 567 / 998 | 0.54 / 0.97 | 0.2 / 0.3 | n/a | 0 | 61 / 65 |
| resume | approach | 10/10 (100%) | 0 | 21 / 26 | 600 / 816 | 0.58 / 0.79 | 0.1 / 0.1 | n/a | 0 | 61 / 68 |
| resume | grasp | 10/10 (100%) | 0 | 23 / 26 | 632 / 780 | 0.61 / 0.76 | 0.1 / 0.1 | n/a | 0 | 67 / 68 |
| resume | lift | 10/10 (100%) | 0 | 21 / 22 | 452 / 621 | 0.42 / 0.56 | 4.0 / 4.4 | n/a | 0 | 61 / 68 |
| resume | **all** | 40/40 (100%) | 0 | 22 / 25 | 567 / 919 | 0.52 / 0.90 | 0.1 / 4.0 | n/a | 0 | 62 / 68 |

160 trials, 0 invalid (not counted), 2 with a retried scene reset. Still: stopped arm within 10 mm over 5 s, from 1 s after the hold. Picked: rise ≥ 0.05 m. Percentiles are nearest-rank; with few trials p90 is close to the maximum.

- trial 47 (redirect @ lift, rep 3): tangerine not picked (rise Some(0.0) m)
- trial 79 (redirect @ lift, rep 5): tangerine not picked (rise Some(0.0) m)
- trial 95 (redirect @ lift, rep 6): tangerine not picked (rise Some(0.049000000000000044) m)
