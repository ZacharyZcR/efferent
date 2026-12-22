# Efferent harness protocol v1

One process owns one robot and accepts one trusted controller. The controller can
change the current intent, interrupt it, and monitor progress while the model,
approval prompt or driver is busy. Disconnecting ends the session. A new process
starts a new session with no replay or automatic resumption.

## Launch and trust

For a local chat endpoint, launch the child with private stdin and stdout pipes.

```sh
efferent serve --robot sim --provider openai --model local \
  --base-url http://127.0.0.1:8000/v1 --key none
```

The default is `--approval tty`. Each motion, resume, preflight or fault recovery
requires a fresh four-digit answer on `/dev/tty`. No terminal means refusal.
Keep the terminal separate from the protocol pipes. There is no
`--no-approval`. Simulators can explicitly use `--approval host` to let the
controller answer individual requests. **Hardware mode rejects host approval
at startup.** An external driver must declare `capabilities.simulated: true`
or the launcher must select `--hardware-ack` and terminal approval. Use only
trusted drivers. Efferent relies on their declarations. Existing hardware
limits, heartbeat checks and the preflight gate still apply.

For a native controller connecting later, generate a new secret for each process
and keep its file in a private directory.

```sh
umask 077
dir=$(mktemp -d)
openssl rand -hex 32 > "$dir/token"
efferent serve --robot sim --provider openai --model local \
  --base-url http://127.0.0.1:8000/v1 --key none --approval host \
  --listen ws://127.0.0.1:8765 --token-file "$dir/token"
```

* Only numeric IPv4 or IPv6 loopback addresses are accepted. Port zero lets
  the OS choose a port. Read the bound address from stderr.
* The token file must be a regular file owned by the effective user, with no
  group or other access and no final symlink. Supply 32–128 random hexadecimal
  digits, optionally followed by LF. Remove the file after use.
* Upgrade at `/` within 1500 ms, with exactly one `Host` matching the bound
  address and port and one `Authorization: Bearer <token>`. Any `Origin`
  header is refused. Browser UIs need a trusted native intermediary. Never
  put the token in a URL, log, transcript or model request.
* An unsuccessful handshake grants no control. Once upgraded, further
  controllers are refused at handshake. The process never elects a successor.

The harness sits **above** Session and Runner. Text goes through the same Chat,
batch validation, planning, approval and execution path as `efferent run`.
The [driver protocol](driver-protocol.md) sits **below** Runner. Its goal IDs,
commands, cancel operations and deadman stay on the robot side. The harness
accepts no tool calls, joint targets, raw audio or provider events. A voice
bridge can capture the current turn at speech onset, interrupt it, and send
the final transcript as a fresh input after the stop. Drop stale transcripts.

## Framing and handshake

Use one UTF-8 JSON object per LF-terminated line on stdio, flushed on every
frame. Stdout carries only frames. Diagnostics go to stderr. On WebSocket use
one Text message per object without a line terminator. Use application-level
heartbeats. A binary message or other non-Text input ends the connection.
Both transports limit the encoded object to 65,536 bytes, excluding the stdio LF.
Invalid UTF-8, malformed objects, repeated keys, extra fields, missing fields,
unknown commands, out-of-range values and oversized frames terminate control.
An unterminated final line is discarded on EOF. Ignore new fields on downlink.

Every frame has `type`, `sid` and `seq`. Protocol counters are unsigned integers
up to 2^53 − 1. End the session before counters run out.

| Field | Rule |
| --- | --- |
| `sid` | Server-generated 128-bit nonce, 32 lowercase hexadecimal digits. Check on every frame. A mismatch closes the connection. |
| `seq` | Each direction starts at 1 and increments by exactly one per frame, including heartbeats. A forward gap closes control. A repeated upstream number returns `duplicate` without execution. Close on any downstream discontinuity. |
| `epoch` | Runner generation. Compare for equality only. It can advance several times within a turn and advances on return to idle. |
| `turn_id` | Session intent number, starting at 1. Zero identifies preflight. Idle uses JSON `null`. A single turn can span multiple model calls and jobs. |

The server sends `hello` first. Reply with `open` version 1 within five seconds.
No model call or probe motion may precede open. A wrong version or another
initial command closes the connection. Example in wire order, alternating
directions as indicated by the frame types.

```jsonl
{"type":"hello","sid":"0123456789abcdef0123456789abcdef","seq":1,"version":1,"robot":"sim","pack":"g1d","hardware":false,"approval":"host","ping_ms":500,"timeout_ms":1500}
{"type":"open","sid":"0123456789abcdef0123456789abcdef","seq":1,"version":1}
{"type":"ack","sid":"0123456789abcdef0123456789abcdef","seq":2,"reply_to":1}
{"type":"state","sid":"0123456789abcdef0123456789abcdef","seq":3,"epoch":0,"turn_id":null,"phase":"idle","job":null,"lock":null}
{"type":"input","sid":"0123456789abcdef0123456789abcdef","seq":2,"epoch":0,"turn_id":null,"text":"Home the left arm"}
```

## Commands and receipts

Use the last `state` observed **when the user acted**. Never update an old
command with fresh counters. `text` must contain non-whitespace and fit in
8,192 UTF-8 bytes. It is always user content. Only the control reader decodes
commands. Never interpret model answers, transcripts or tool output as frames.

| Type | Required fields in addition to the envelope | Effect |
| --- | --- | --- |
| `open` | `version: 1` | Once, as the first command. Starts preflight for hardware, otherwise enters idle. |
| `input` | `epoch`, `turn_id: null`, `text` | Starts a new intent only when idle and unlocked. Busy input is rejected. No motion queue. |
| `steer` | `epoch`, `turn_id`, `text` | Replaces an active ordinary intent. Withdraws approval, hushes, stops and drains. Starts a new turn only once the robot is unlocked. |
| `interrupt` | `turn_id` | High priority, independent of epoch. Stops only that active turn. Also discards an unstarted replacement during stopping. Never asks the model to continue. Zero cancels preflight and ends the process. |
| `approve` | `epoch`, `turn_id`, `request_id`, Boolean `allow` | Host mode only. Redeems one live request. |
| `confirm` | `epoch`, `turn_id: null`, `lock_id` | Idle with an unconfirmed lock from an ordinary stop or loss of contact. Checks liveness, checks the outstanding goal and retries cancellation if necessary. |
| `recover` | `epoch`, `turn_id: null`, `lock_id` | Idle with this recoverable fault and no unsettled goal. Requires separate approval, driver recovery and a successful liveness check. |
| `pong` | `reply_to` | Echo the outstanding application ping's sequence number. No receipt. Other traffic and stale pongs do not extend the deadline. |

A valid command consumes its sequence even on business rejection. `ack` carries
`reply_to` and indicates acceptance only. Correlate by that number since
interrupts can overtake queued commands. `reject` carries `reply_to` and `code`
and is immediately followed by a full state. Codes are `duplicate`, `busy`,
`stale_epoch`, `stale_turn`, `stale_request`, `stale_lock`, `locked` and
`forbidden`. Resending with a new sequence creates a new operation.

## State and events

Only `state` updates the counters to use for the next operation. Each snapshot
contains `epoch`, `turn_id`, `phase`, `job` (number or null) and `lock` (null
or an object with `id`, `kind` and human-readable `why`). Each replacement lock
gets a fresh ID. An unsolicited idle fault updates the lock without starting a model
turn. A replacement withdraws any pending recovery. Only the controller can
initiate recovery in serve mode. Use `kind` for decisions. `unconfirmed` normally permits confirmation,
`recoverable` can permit recovery, and `fatal` lasts for the whole session.

* Hardware starts in `preflight` on turn zero. Refusal or failure ends the
  session. Only a passing probe permits ordinary input.
* `idle` can enter `thinking` or a new maintenance turn in `checking`.
  Both maintenance operations return to idle without resuming prior motion.
* A pending decision enters `approval`. Accepted motion enters `running`.
  Job completion can return to thinking within the same turn. A refusal
  or expiry ends the turn without asking the model to retry.
* `stopping` covers cancellation and cleanup, including late job completions.
  Wait for the next snapshot. An interrupted plan can be resumed only after
  a new request, revalidation and approval. `closing` is terminal. On loss
  there may be no final snapshot.

After `open`, the tabletop pack samples `state.gripper.holding` during `carry`
and the `raise` phase of `pick`, waiting 50 ms between reads. An explicit
`true` followed by `false` in the same guarded job triggers a local grasp-loss
reflex. No command or model tool can trigger or disable it. This is a software
stop tested only in simulation, without tactile feedback.

The reflex aborts model work, withdraws approval, discards any pending
replacement and advances the epoch into `stopping`. The server waits for the
stop report and drains late completions without waking the model. The old
turn receives `reflex`, `hold` for the stopped job and `turn_end` with status
`interrupted`. The next `idle` snapshot has a fresh epoch, null `turn_id` and
`job`, and the current `lock`. An unconfirmed reflex stop stays locked for the
session. Both `confirm` and `recover` return `locked` while the reflex gate is
set. After a confirmed stop, forward only fresh human instructions in `input`
or a subsequent `steer`. Stop words keep the gate closed. Resuming still needs
approval. No motion or regrasp starts automatically.

An `event` carries its source `epoch`, `turn_id` and a public `record` from the
session log. The record has `kind`, relative seconds `t` for display, and the
fields below. Keep the local log private. Launch configuration, upstream error
details, terminal codes and protocol credentials are excluded from publication.

| Kinds | Record fields |
| --- | --- |
| `person`, `answer`, `say` | `text`. Complete assistant content is in answer. Say is speech. For long answers or speech, concatenate zero-based `part` fragments until `last: true`. |
| `model`, `plan`, `tool` | Model summary `s,text,calls`, structured `plan`, or `out`. Summaries may be clipped. |
| `start`, `progress` | `job,skill,since_utterance_ms` or `job,phase,status,pos_err_mm`. Repeated progress for the same job, phase and status is coalesced. |
| `job`, `stale` | `job` and nested `outcome` with its own `outcome` tag. Stale completions only clean up. |
| `reflex` | `reason` (`grasp lost`) and `detected` in seconds since session start. |
| `hold` | `by` and `stopped` containing `job,kind,info,phase,progress,hold,confirmed,resumable`. Only `confirmed: true` indicates a confirmed hold. For `by: "reflex"`, also `reason` and `from_reflex_ms` since detection. |
| `abandon`, `rejected`, `refused`, `error` | `why`, `why`, `skill` or generic `error` respectively. |
| `fault`, `recover`, `preflight` | Fault class, recovery description (both named `fault`), or `passed`. |
| `hush`, `recovered`, `end` | No additional fields. Hush means stop playback and clear buffered speech. |
| `approval_end`, `turn_end` | Approval `action,status` or turn `status` (`done`, `refused`, `interrupted`, `failed`, `exhausted`). `exhausted` means the model used `ROUNDS_PER_TURN` tool rounds without starting a motion. |

## Approval and loss

By default, a person must approve `recover` on `/dev/tty`. On simulators only,
`--approval host` delegates fault recovery to the trusted host over the control
channel. Sending `recover` requests a separate decision. The host must answer
the resulting `approval.request` with a fresh `approve` frame and `allow: true`
before the driver can attempt recovery.
Hardware mode requires `--approval tty` and rejects `--approval host`.

In host mode an approval snapshot precedes `approval.request`. It includes
`epoch`, `turn_id`, a fresh 128-bit lowercase hex `request_id`, `action`
(`motion`, `resume` or `recover`), the complete runtime description `what` and
remaining `ttl_ms`. Preflight is terminal-only. Display the description as
untrusted plain text, escape controls and ask for a fresh independent decision.
Do not rely on a model summary. An oversized request cannot be approved.

The server holds at most one pending request. Its single-use reply channel
belongs to the original plan or fault and action in this session, epoch and
turn. An answer cannot supply new parameters. The 15-second monotonic deadline
starts on proposal. Status is `allowed`, `denied`, `withdrawn` or `expired`.
A late reply cannot consume a newer request. A request ID provides correlation.
The trusted host itself can send an allow without human presence.

After open the server checks every 500 ms and sends a `ping` when none is
outstanding. Its 1500 ms deadline starts on enqueue. EOF, WebSocket close,
read or write error, a 1500 ms write timeout, lost heartbeat, protocol error,
queue overflow or Ctrl+C closes the start gate irreversibly. Session withdraws
approval, cancels outstanding model work, hushes, stops the job and drains its
cancellation tail. An in-flight start, including the preflight probe, retains
an owner until the goal ID can be cancelled and checked. An unconfirmed stop
or outstanding lock at shutdown produces a nonzero exit. Check the robot
before restarting. Acknowledgement, idle and an empty job slot cannot establish
a confirmed hold.

These deadlines are simulation defaults. Driver deadman protection remains
independent. Neither layer guarantees a real-time stop or replaces independent
device safeguards. This protocol has been tested only with simulated drivers.
