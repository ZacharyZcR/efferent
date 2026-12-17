# Contributing to Efferent

## Prerequisites

- Rust **1.89** or newer (`edition = "2024"`, verified across the default build, `speech`, and `dds`).

## Running checks

The default test suite runs quickly against a fake robot, a scripted model, and a simulated DDS bus—no simulator, GPU, or speech models are required:

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
```

Keep all three clean before opening a pull request.

## Optional features

Efferent keeps optional integrations behind Cargo features so the default build stays small and fast:

| Feature | What it enables | Extra requirements | Local check |
|---|---|---|---|
| *(default)* | Runtime core, Isaac launcher driver, OpenAI-compatible model driver, DDS message/kinematics/simulated-bus code, `efferent-eval` | None | `cargo test` |
| `speech` | Offline Chinese ear (Silero VAD + Paraformer) and mouth (MeloTTS) via `sherpa-onnx` | Build script downloads a prebuilt `sherpa-onnx` static library from GitHub releases (or reads `SHERPA_ONNX_LIB_DIR`; unset `ALL_PROXY`/`all_proxy` if you use an HTTP proxy). Integration tests in `tests/speech.rs` also need the ~420 MB models from `scripts/fetch-speech-models.sh`. | Compile/lint without models: `cargo clippy --features speech --all-targets -- -D warnings`<br>Full tests with models: `cargo test --features speech` |
| `dds` | CycloneDDS transport (`src/dds/cyclone.rs`) and `examples/dds_pick.rs` | CycloneDDS 0.10 (`libddsc` and `idlc`) installed at `CYCLONEDDS_HOME` | `CYCLONEDDS_HOME=/path/to/install cargo clippy --features dds --all-targets -- -D warnings`<br>`CYCLONEDDS_HOME=/path/to/install cargo test --features dds` |

To also run the URDF forward-kinematics check against recorded launcher poses (`src/dds/testdata/launcher_poses.json`), set `EFFERENT_G1D_URDF=/path/to/g1_d_with_dex1_1.urdf` when running `cargo test`.

## Safety-relevant changes

Any change that affects motion safety or runtime invariants **must start with a failing unit test** before the fix or behaviour change is implemented. This includes:

- Preemption, goal cancellation, unconfirmed-stop blocking, and lost-robot aborts (`src/runner.rs`, `src/session.rs`)
- Plan validation and single-motion-per-reply rules (`src/skill.rs`, `src/session.rs`)
- Terminal motion approval (`/dev/tty` isolation and refusal without a terminal, `src/approval.rs`)
- Loopback-only launcher enforcement and tool allowlists (`src/robot.rs`, `src/eval/reset.rs`)
- DDS simulator-only restrictions, conflict detection, and hold/freeze rules (`src/dds/`)
- Credential/header redaction and HTTPS/loopback key rules (`src/model.rs`, `src/lib.rs`)

Write the test against the fake robot, fake model, or simulated bus so it runs in `cargo test` in milliseconds.

## Commits and pull requests

- Make small, focused commits with clear English subject lines in the imperative mood (for example: `Treat an unconfirmed stop as blocking`).
- Keep dependencies minimal; explain the reason for any new crate in the pull request.
- Do not include API keys, auth files, or local `runs/` logs in commits.
- By contributing, you agree that your contributions are licensed under the [Apache License 2.0](LICENSE).
