# Evaluation results

Raw data of `efferent-eval` runs. Each directory has `trials.jsonl` (one record per trial), `summary.md`, and per trial the session log (`trial-NNN.jsonl`) and the robot record (`trial-NNN.robot.json`). Metrics and verdicts are defined in [docs/eval.md](../../docs/eval.md).

| Directory | What | Conditions |
|---|---|---|
| `2026-12-17-launcher/` | Full matrix: 4 phases × 4 kinds × 10 trials, launcher backend | Runtime on a workstation (WSL2), simulator on a remote GPU host reached through an SSH tunnel. Simulator instance 1 of three running on the host (real-time factor about 0.26). Runtime at main `0a56ea2` plus the grip-goal pruning fix. Started 2026-12-17 17:52 CST (09:52 UTC). |
| `2026-12-17-launcher-qwen4/` | The same full matrix with 5 trials per cell, Qwen4-35B-A3B (self-hosted, vLLM, OpenAI-compatible API) | Launcher backend, binary from main `c9701bb`. Recorded separately; see its commit for the run. |
| `eval-small-launcher-20261217-091342/` | Backend comparison: stop and redirect × pregrasp and grasp × 3, launcher backend | Runtime on the simulator host itself, no tunnel. Simulator instance 0, at least two instances running; real-time factor not recorded (0.25–0.33 measured that day). Binary built from main `60deb4b` with `--features dds`, the same binary for both backends. 09:13–09:23 UTC. |
| `eval-small-dds-20261217-092358/` | The same matrix, DDS backend (`--robot dds`) | Same host, instance and binary as the row above. 09:23–09:41 UTC. Also `dds.jsonl`: the DDS driver's goal and freeze events. |

All runs: Isaac Sim 6.2 + Isaac Lab 3.0, `unitree_sim_isaaclab` supermarket task with the Unitree G1-D (Dex1 grippers) at the produce counter, DeepSeek V4.1 Flash unless noted, utterances injected as text, approval off.

The first full matrix (camera unavailable to the model) lost its raw data; its summary is in [docs/eval.md](../../docs/eval.md#earlier-run-first-full-matrix-camera-unavailable).
