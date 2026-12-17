Provider: `openai`, model: `qwen4-35b-a3b`

| kind | phase | success | invalid | hold ms p50 / p90 | replan ms p50 / p90 | model turn s p50 / p90 | still mm p50 / p90 | stale resends | aborted | trial wall s p50 / p90 |
|---|---|---|---|---|---|---|---|---|---|---|
| stop | pregrasp | 5/5 (100%) | 0 | 21 / 22 | – | 0.48 / 0.60 | 0.3 / 0.3 | 0 | 0 | 32 / 33 |
| stop | approach | 5/5 (100%) | 0 | 21 / 24 | – | 0.46 / 0.73 | 0.1 / 0.1 | 0 | 0 | 40 / 40 |
| stop | grasp | 5/5 (100%) | 0 | 23 / 26 | – | 0.50 / 0.52 | 0.1 / 0.1 | 0 | 0 | 45 / 46 |
| stop | lift | 5/5 (100%) | 0 | 22 / 23 | – | 0.54 / 0.87 | 4.5 / 4.9 | 0 | 0 | 55 / 55 |
| stop | **all** | 20/20 (100%) | 0 | 21 / 23 | – | 0.50 / 0.73 | 0.1 / 4.5 | 0 | 0 | 40 / 55 |
| cancel | pregrasp | 5/5 (100%) | 0 | 21 / 28 | – | 0.66 / 1.07 | 73.9 / 84.7 | 0 | 0 | 29 / 30 |
| cancel | approach | 5/5 (100%) | 0 | 21 / 25 | – | 0.72 / 1.13 | 126.1 / 132.8 | 0 | 0 | 42 / 43 |
| cancel | grasp | 5/5 (100%) | 0 | 23 / 25 | – | 1.07 / 2.16 | 0.1 / 161.7 | 0 | 0 | 47 / 53 |
| cancel | lift | 5/5 (100%) | 0 | 21 / 25 | – | 1.39 / 3.35 | 3.6 / 4.5 | 0 | 0 | 63 / 65 |
| cancel | **all** | 20/20 (100%) | 0 | 21 / 25 | – | 0.91 / 2.03 | 4.5 / 132.8 | 0 | 0 | 43 / 63 |
| redirect | pregrasp | 5/5 (100%) | 0 | 21 / 24 | 815 / 1204 | 0.73 / 1.11 | 5.4 / 5.5 | 0 | 0 | 52 / 57 |
| redirect | approach | 5/5 (100%) | 0 | 21 / 23 | 660 / 713 | 0.60 / 0.66 | 7.0 / 7.0 | 0 | 0 | 60 / 68 |
| redirect | grasp | 5/5 (100%) | 0 | 22 / 25 | 1365 / 1734 | 1.34 / 1.68 | 0.6 / 8.5 | 0 | 0 | 70 / 73 |
| redirect | lift | 3/5 (60%) | 0 | 21 / 22 | 1767 / 2164 | 1.75 / 2.14 | 4.2 / 4.3 | 0 | 0 | 82 / 88 |
| redirect | **all** | 18/20 (90%) | 0 | 21 / 23 | 992 / 1767 | 0.91 / 1.75 | 4.6 / 7.0 | 0 | 0 | 66 / 82 |
| resume | pregrasp | 5/5 (100%) | 0 | 23 / 24 | 278 / 326 | 0.25 / 0.29 | 0.2 / 0.2 | n/a | 0 | 65 / 66 |
| resume | approach | 5/5 (100%) | 0 | 22 / 24 | 435 / 509 | 0.41 / 0.49 | 0.1 / 0.1 | n/a | 0 | 67 / 69 |
| resume | grasp | 5/5 (100%) | 0 | 21 / 49 | 292 / 518 | 0.27 / 0.49 | 0.1 / 0.1 | n/a | 0 | 67 / 67 |
| resume | lift | 5/5 (100%) | 0 | 21 / 24 | 473 / 663 | 0.45 / 0.64 | 4.1 / 4.5 | n/a | 0 | 67 / 68 |
| resume | **all** | 20/20 (100%) | 0 | 22 / 24 | 326 / 509 | 0.29 / 0.49 | 0.1 / 4.1 | n/a | 0 | 66 / 68 |

80 trials, 0 invalid (not counted). Still: stopped arm within 10 mm over 5 s, from 1 s after the hold. Picked: rise ≥ 0.05 m. Percentiles are nearest-rank; with few trials p90 is close to the maximum.

- trial 47 (redirect @ lift, rep 3): tangerine not picked (rise Some(0.0) m)
- trial 63 (redirect @ lift, rep 4): tangerine not picked (rise Some(0.0) m)
