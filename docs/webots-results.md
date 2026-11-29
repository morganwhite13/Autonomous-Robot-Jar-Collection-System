# Webots results

Both worlds run headless in Webots by `tools/run-in-webots.sh`, each with a 1500 s simulated-time limit: v1 on 2026-11-06, v2 and v2-hand-tuned on 2026-11-29 (v1 is unchanged, so its run wasn't repeated). An observer supervisor judges every run the same way: a jar counts as delivered once it rests in the drop-off lane for 5 s.

| | v1 | v2 | v2-hand-tuned |
|---|---|---|---|
| Jars delivered | 0/5 | 5/5 | 5/5 |
| Jars the controller says it delivered | 4 | 5 | 5 |
| Mission time (last jar delivered) | did not finish (stopped at 1500 s (25.0 min)) | 812 s (13.5 min) | 850 s (14.2 min) |
| Jar delivery times (s) | - | 202, 330, 486, 643, 812 | 192, 350, 512, 678, 850 |
| Stuck in one place from | 1204 s to the end | - | - |
| Distance driven | 281 m | 252 m | 276 m |
| Jars knocked out of the drop-off lane afterwards | 0 | 0 | 0 |
| Approach aborted | 7 | 0 | 0 |
| Full scan saw no jar | 0 | 0 | 0 |
| Whole search failed | 1 | 0 | 0 |
| Drive stalled or timed out (v2 detects these; v1 cannot) | 0 | 0 | 0 |

![Paths driven in Webots: v1 orange, v2 blue, v2-hand-tuned (if run) green](images/webots-paths.svg)
