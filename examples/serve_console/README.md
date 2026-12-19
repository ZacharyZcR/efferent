# Efferent serve console

Control one **local simulator** from one browser tab. The Python 3.9+ standard
library bridge owns the private stdin/stdout pipes of a real `efferent serve`
process. The page needs no build, packages, CDN or API key.

**Simulation only.** Hardware mode requires `--approval tty` and human approval
on `/dev/tty`. The bridge refuses hardware and non-host approval before sending
`open`. INTERRUPT is a request to stop a turn. It cannot replace an independent
hardware emergency stop. See [SECURITY.md](../../SECURITY.md) and the
[v1 protocol](../../docs/serve-protocol.md).

## Try it offline

From the repository root on Linux, build once and launch the console.

```sh
cargo build --bin efferent
python3 examples/serve_console/bridge.py --robot sim
```

The bridge prints a random-port `http://127.0.0.1:…/` address and asks your
browser to open it. Use `--no-browser` to open that address yourself or
`--efferent /path/to/efferent` to select another build. Keep the terminal open.

1. Click **pick apple** to fill the input, then press **Enter**. The button
   shows the outgoing frame type, `input` when idle and `steer` during a turn.
2. Review the complete plan, request ID and countdown. **Deny** or let it
   expire to refuse. **Allow** applies once to this plan only.
3. Try **pick tangerine** and press **Enter** during approval or motion.
   Steering withdraws the previous request or stops the job before a fresh
   turn. Review and approve the replacement separately.
4. Press **Esc** or click **INTERRUPT** during motion. Check the session
   events for `hold` with `stopped.confirmed: true`. An `ack`, idle status or
   empty job slot alone cannot establish a confirmed hold. Toggle **Hide
   ping/pong** to inspect the independent heartbeat.
5. On an idle lock, **Confirm** checks an unconfirmed stop. **Recover**
   requests recovery for a recoverable fault and needs its own approval.
   A fatal lock persists for the session.

The default model is a small scripted Chat endpoint on the same loopback
server. It recognizes only the exact demo button texts. Planning, approvals,
jobs and cancellation run in Efferent. For free-form instructions, supply a
trusted local OpenAI-compatible model with tool calling and no authentication.

```sh
python3 examples/serve_console/bridge.py --robot sim \
  --base-url http://127.0.0.1:8000/v1 --model local
```

## Seven-axis Franka Panda in MuJoCo

The optional simulator has its own dependencies. Follow the
[CPU setup](../../docs/mujoco.md#run-on-a-cpu) and
[Franka asset instructions](../../docs/franka-sim.md#model-and-assets).
From the repository root, launch the simulated Panda in `a1_redirect`.

```sh
export EFFERENT_MUJOCO_PYTHON="$HOME/.local/share/efferent-mujoco/bin/python3"
export MUJOCO_GL=osmesa
python3 tools/drivers/fetch_franka_assets.py
python3 examples/serve_console/bridge.py --robot ext \
  --driver-cmd '"$EFFERENT_MUJOCO_PYTHON" tools/drivers/franka_mujoco_driver.py --scene a1_redirect'
```

The bridge selects `--pack tabletop`. Try **pick red**, wait for the lift to
finish, then **carry to A**. During travel, steer with **carry to B**.
The carry commands move above a target without releasing the block.
Use only a trusted simulator command. Efferent runs it via a shell and relies
on the driver's simulation declaration. Never connect a physical arm.

## Session boundary

- The bridge binds only `127.0.0.1`, checks the exact Host and rejects
  cross-origin requests. Browser commands require a matching Origin.
  Same-origin EventSource can omit Origin with matching Fetch Metadata.
  Local processes can forge these headers. Use a trusted single-user machine
  and browser. Do not forward the port or expose it through a proxy.
- One SSE stream carries frames in both directions. Each command carries the
  session and turn observed in the page. The bridge checks the snapshot and
  adds the next sequence number. It never retries a stale command.
  Keep the frame view and Efferent's `runs/` logs private.
- Close the tab or press **Ctrl+C** to end the session. On stream loss, SIGINT
  or SIGTERM the bridge closes stdin and waits for Efferent's shutdown.
  Refreshing also disconnects. Start a new process for a new session. Check
  the simulator and terminal before restarting after a nonzero exit.

Run the deterministic tests from the repository root with
`python3 -m unittest examples/serve_console/test_bridge.py`. They use a fake
child and require neither a Rust build nor MuJoCo.
