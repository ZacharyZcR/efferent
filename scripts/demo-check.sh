#!/usr/bin/env bash
# Read-only pre-flight check for an Efferent demo (never moves the robot).
# Checks launcher reachability, sim_status, all three cameras, arm home poses,
# produce-counter object reachability, model key readability, and (with --speech)
# offline speech model files. Exits non-zero if any check fails.
set -uo pipefail

LAUNCHER="http://127.0.0.1:18090"
KEY_SRC="auth:deepseek"
CHECK_SPEECH=0
MODELS_DIR="${EFFERENT_MODELS:-$HOME/.cache/efferent/models}"
HOME_TOL_MM="25"

usage() {
  cat <<'EOF'
Usage: scripts/demo-check.sh [options]

Read-only pre-flight check before a demo (never moves the robot).

Options:
  --launcher URL      Loopback launcher URL [default: http://127.0.0.1:18090]
  --key SPEC          Key source: auth:<entry>, env:<VAR>, or none [default: auth:deepseek]
  --speech            Also check offline speech models (VAD, ASR, TTS)
  --models DIR        Speech model directory [default: $EFFERENT_MODELS or ~/.cache/efferent/models]
  --home-tol-mm NUM   Max allowed TCP distance from home pose in mm [default: 25]
  -h, --help          Show this help
EOF
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --launcher)
      LAUNCHER="${2:?--launcher needs a URL}"
      shift 2
      ;;
    --key)
      KEY_SRC="${2:?--key needs auth:<entry>, env:<VAR>, or none}"
      shift 2
      ;;
    --speech)
      CHECK_SPEECH=1
      shift
      ;;
    --models)
      MODELS_DIR="${2:?--models needs a directory}"
      shift 2
      ;;
    --home-tol-mm)
      HOME_TOL_MM="${2:?--home-tol-mm needs a number}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

LAUNCHER="${LAUNCHER%/}"
FAILURES=0

ok() {
  printf '  ok   %-18s %s\n' "$1" "$2"
}

fail() {
  FAILURES=$((FAILURES + 1))
  printf '  FAIL %-18s %s\n' "$1" "$2"
  if [ -n "${3:-}" ]; then
    printf '       -> fix: %s\n' "$3"
  fi
}

call_tool() {
  local name="$1"
  local args="$2"
  curl -fsS --noproxy '*' --max-time 8 \
    -X POST "${LAUNCHER}/api/agent/call" \
    -H 'Content-Type: application/json' \
    -d "{\"name\":\"${name}\",\"arguments\":${args}}"
}

echo "Efferent demo pre-flight check (read-only)"
echo "  launcher: ${LAUNCHER}"
echo "  key:      ${KEY_SRC}"
if [ "$CHECK_SPEECH" -eq 1 ]; then
  echo "  models:   ${MODELS_DIR}"
fi
echo ""

# 0. Verify launcher URL is loopback (same rule as IsaacLauncher).
if ! python3 - "$LAUNCHER" <<'PY'
import sys, urllib.parse
u = urllib.parse.urlparse(sys.argv[1])
ok = (u.scheme == "http") and (u.hostname in ("127.0.0.1", "localhost", "::1"))
sys.exit(0 if ok else 1)
PY
then
  fail "launcher-url" "must be http://127.0.0.1, localhost, or [::1] (got ${LAUNCHER})" \
    "Forward a remote simulator with: ssh -N -L 18090:127.0.0.1:8090 <sim-host>"
  echo ""
  echo "Summary: ${FAILURES} check(s) failed."
  exit 1
fi

# 1. Launcher reachable & sim_status running.
TMP_RESP=$(mktemp)
TMP_CAM=$(mktemp)
trap 'rm -f "$TMP_RESP" "$TMP_CAM"' EXIT

if call_tool "sim_status" '{"lines":0}' >"$TMP_RESP" 2>/dev/null; then
  SIM_CHECK=$(python3 - "$TMP_RESP" <<'PY'
import json, sys
try:
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        body = json.load(f)
except Exception as e:
    print(f"ERR invalid JSON: {e}")
    sys.exit(0)
if body.get("ok") is not True:
    print(f"ERR launcher returned ok=false: {body.get('error', body)}")
    sys.exit(0)
st = (body.get("data") or {}).get("status") or {}
running = st.get("running") is True
phase = st.get("phase") or "unknown"
task = st.get("task") or "-"
if running and phase == "running":
    print(f"OK {task}")
else:
    print(f"ERR running={running}, phase={phase}, task={task}")
PY
)
  case "$SIM_CHECK" in
    OK\ *)
      ok "sim_status" "running (${SIM_CHECK#OK })"
      ;;
    *)
      fail "sim_status" "${SIM_CHECK#ERR }" \
        "Check that the simulator is running on the simulator host"
      ;;
  esac
else
  fail "sim_status" "cannot reach ${LAUNCHER}/api/agent/call" \
    "Check the SSH tunnel to the simulator (e.g. ssh -N -L 18090:127.0.0.1:8090 <sim-host>)"
fi

# 2. All three cameras return HTTP 200 with a valid JPEG payload.
for cam in head left_wrist right_wrist; do
  HTTP_CODE=$(curl -sS --noproxy '*' --max-time 8 -o "$TMP_CAM" -w '%{http_code}' \
    "${LAUNCHER}/api/camera?camera=${cam}" 2>/dev/null || true)
  HTTP_CODE="${HTTP_CODE:-000}"
  if [ "$HTTP_CODE" = "200" ]; then
    CAM_INFO=$(python3 - "$TMP_CAM" <<'PY'
import sys
data = open(sys.argv[1], "rb").read()
if len(data) < 1000 or not data.startswith(b"\xff\xd8"):
    print(f"ERR invalid JPEG ({len(data)} bytes)")
else:
    print(f"OK {len(data)} bytes")
PY
)
    case "$CAM_INFO" in
      OK\ *)
        ok "camera:${cam}" "HTTP 200 (${CAM_INFO#OK })"
        ;;
      *)
        fail "camera:${cam}" "HTTP 200 but ${CAM_INFO#ERR }" \
          "Restart the simulator so its camera publisher (teleimager) republishes frames"
        ;;
    esac
  else
    fail "camera:${cam}" "HTTP ${HTTP_CODE}" \
      "Check the simulator's camera publisher (teleimager) on the simulator host, or restart the simulator"
  fi
done

# 3. Both arms near home pose ([0.42, +0.15, 0.87] / [0.42, -0.15, 0.87]).
if call_tool "get_ee_pose" '{"target":"sim"}' >"$TMP_RESP" 2>/dev/null; then
  POSE_CHECK=$(python3 - "$TMP_RESP" "$HOME_TOL_MM" <<'PY'
import json, math, sys
tol = float(sys.argv[2])
try:
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        body = json.load(f)
except Exception as e:
    print(f"ERR invalid JSON: {e}")
    sys.exit(0)
if body.get("ok") is not True:
    print(f"ERR {body.get('error', 'get_ee_pose failed')}")
    sys.exit(0)
data = body.get("data") or {}
rest = {"left": [0.42, 0.15, 0.87], "right": [0.42, -0.15, 0.87]}
parts = []
bad = []
for arm in ("left", "right"):
    pos = (data.get(arm) or {}).get("pos")
    if not isinstance(pos, list) or len(pos) != 3:
        bad.append(f"{arm}: missing pos")
        continue
    d_mm = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, rest[arm]))) * 1000.0
    parts.append(f"{arm} {d_mm:.1f} mm")
    if d_mm > tol:
        bad.append(f"{arm} is {d_mm:.1f} mm from home (> {tol:.0f} mm)")
if bad:
    print("ERR " + "; ".join(bad))
else:
    print("OK " + ", ".join(parts) + f" (tol {tol:.0f} mm)")
PY
)
  case "$POSE_CHECK" in
    OK\ *)
      ok "arms-home" "${POSE_CHECK#OK }"
      ;;
    *)
      fail "arms-home" "${POSE_CHECK#ERR }" \
        "Open grippers and move both arms to home pose before starting the demo"
      ;;
  esac
else
  fail "arms-home" "get_ee_pose request failed" \
    "Ensure the simulator is running and the launcher is reachable"
fi

# 4. Robot positioned at the produce counter (apple and tangerine visible & within workspace).
for fruit in apple tangerine; do
  if call_tool "scene_get_objects" "{\"query\":\"${fruit}\",\"limit\":6}" >"$TMP_RESP" 2>/dev/null; then
    OBJ_CHECK=$(python3 - "$TMP_RESP" "$fruit" <<'PY'
import json, sys
fruit = sys.argv[2]
try:
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        body = json.load(f)
except Exception as e:
    print(f"ERR invalid JSON: {e}")
    sys.exit(0)
if body.get("ok") is not True:
    print(f"ERR {body.get('error', 'scene_get_objects failed')}")
    sys.exit(0)
props = (body.get("data") or {}).get("scene_props") or []
cands = []
for p in props:
    raw = p.get("name") or ""
    short = raw.split("/")[3] if len(raw.split("/")) > 3 else raw
    if "basket" in short:
        continue
    pos = p.get("pos_base")
    if isinstance(pos, list) and len(pos) == 3:
        cands.append((pos[0], short, pos))
if not cands:
    print(f"ERR no {fruit} found in scene")
    sys.exit(0)
cands.sort(key=lambda x: x[0])
_, name, pos = cands[0]
# Same workspace check as src/skill.rs: x in [0.20, 0.70], y in [-0.45, 0.45], z in [0.62, 1.10]
x, y, z = pos
in_box = (0.20 <= x <= 0.70) and (-0.45 <= y <= 0.45) and (0.62 <= z <= 1.10)
if in_box:
    print(f"OK {name} at [{x:.3f}, {y:.3f}, {z:.3f}]")
else:
    print(f"ERR nearest {name} at [{x:.3f}, {y:.3f}, {z:.3f}] is outside counter reach")
PY
)
    case "$OBJ_CHECK" in
      OK\ *)
        ok "stance:${fruit}" "${OBJ_CHECK#OK }"
        ;;
      *)
        fail "stance:${fruit}" "${OBJ_CHECK#ERR }" \
          "Drive the robot back to the produce counter on the simulator host, or reset the scene"
        ;;
    esac
  else
    fail "stance:${fruit}" "scene_get_objects(${fruit}) request failed" \
      "Ensure the simulator is running and the launcher is reachable"
  fi
done

# 5. Model key readability (never prints the secret).
case "$KEY_SRC" in
  none)
    ok "model-key" "none (no auth key required)"
    ;;
  auth:*)
    ENTRY="${KEY_SRC#auth:}"
    AUTH_FILE="${HOME}/.pi/agent/auth.json"
    KEY_CHECK=$(python3 - "$AUTH_FILE" "$ENTRY" <<'PY'
import json, os, sys
path, entry = sys.argv[1], sys.argv[2]
if not os.path.isfile(path):
    print(f"ERR file not found: {path}")
    sys.exit(0)
try:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
except Exception:
    print(f"ERR cannot parse JSON: {path}")
    sys.exit(0)
val = (data.get(entry) or {}).get("key")
if isinstance(val, str) and len(val) > 0:
    print(f"OK {entry}.key readable from ~/.pi/agent/auth.json")
else:
    print(f"ERR missing or empty '{entry}.key' in {path}")
PY
)
    case "$KEY_CHECK" in
      OK\ *)
        ok "model-key" "${KEY_CHECK#OK }"
        ;;
      *)
        fail "model-key" "${KEY_CHECK#ERR }" \
          "Populate '${ENTRY}.key' in ~/.pi/agent/auth.json or pass --key env:<VAR>"
        ;;
    esac
    ;;
  env:*)
    VAR="${KEY_SRC#env:}"
    if [ -n "${!VAR:-}" ]; then
      ok "model-key" "env:${VAR} is set (value hidden)"
    else
      fail "model-key" "environment variable ${VAR} is unset or empty" \
        "Export ${VAR} in the shell or pass --key auth:deepseek"
    fi
    ;;
  *)
    fail "model-key" "invalid --key format '${KEY_SRC}'" \
      "Use auth:<entry>, env:<VAR>, or none"
    ;;
esac

# 6. Optional: offline speech models (--speech).
if [ "$CHECK_SPEECH" -eq 1 ]; then
  MISSING=()
  for rel in \
    "silero_vad_v5.onnx" \
    "sherpa-onnx-paraformer-zh-2023-09-14/model.int8.onnx" \
    "sherpa-onnx-paraformer-zh-2023-09-14/tokens.txt" \
    "vits-melo-tts-zh_en/model.onnx" \
    "vits-melo-tts-zh_en/lexicon.txt" \
    "vits-melo-tts-zh_en/tokens.txt" \
    "vits-melo-tts-zh_en/date.fst" \
    "vits-melo-tts-zh_en/number.fst" \
    "vits-melo-tts-zh_en/phone.fst" \
    "vits-melo-tts-zh_en/new_heteronym.fst"
  do
    if [ ! -s "${MODELS_DIR}/${rel}" ]; then
      MISSING+=("$rel")
    fi
  done
  if [ ! -d "${MODELS_DIR}/vits-melo-tts-zh_en/dict" ]; then
    MISSING+=("vits-melo-tts-zh_en/dict/")
  fi
  if [ "${#MISSING[@]}" -eq 0 ]; then
    ok "speech-models" "VAD, Paraformer, and MeloTTS present in ${MODELS_DIR}"
  else
    fail "speech-models" "missing ${#MISSING[@]} file(s) in ${MODELS_DIR}: ${MISSING[*]}" \
      "Run: scripts/fetch-speech-models.sh ${MODELS_DIR}"
  fi
fi

echo ""
if [ "$FAILURES" -eq 0 ]; then
  echo "Summary: all checks passed."
  exit 0
else
  echo "Summary: ${FAILURES} check(s) failed."
  exit 1
fi
