#!/usr/bin/env bash
# Launch the CARLA parking server if needed, run the 01E multi-round
# model-decision navigation to the declared goal, and stop the server only if
# this script started it. The Taichu service on 127.0.0.1:8100 is used as-is
# and is never started, stopped or reconfigured here.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CARLA_LINUX="${CARLA_LINUX:-/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux}"
PYTHON="${CARLA_PYTHON:-/home/gaosong/workspace/.venv-carla010/bin/python}"
PORT="${CARLA_PORT:-2000}"
QUALITY="${CARLA_QUALITY:-Epic}"
OUT_DIR="${OUT_DIR:-$REPO_ROOT/docs/evidence/carla-01e}"
SERVER_LOG="${CARLA_SERVER_LOG:-/tmp/carla_vln_navigate_server.log}"
SERVER_PATTERN="CarlaUnreal(\.sh|-Linux-Shipping).*-carla-rpc-port=$PORT"

port_open() {
    (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null
}

if port_open "$PORT"; then
    echo "Using already-running CARLA server on port $PORT (left running afterwards)."
else
    echo "Starting CARLA server on port $PORT (quality=$QUALITY) ..."
    pushd "$CARLA_LINUX" >/dev/null
    nohup setsid ./CarlaUnreal.sh \
        -RenderOffScreen -nosound -quality-level="$QUALITY" -carla-rpc-port="$PORT" \
        </dev/null >"$SERVER_LOG" 2>&1 &
    popd >/dev/null
    STARTED=1
    for _ in $(seq 1 120); do
        if port_open "$PORT"; then
            break
        fi
        if ! pgrep -f "$SERVER_PATTERN" >/dev/null; then
            echo "CARLA server exited during startup. Recent log:"
            tail -20 "$SERVER_LOG" || true
            exit 1
        fi
        sleep 1
    done
    if ! port_open "$PORT"; then
        echo "Timed out waiting for CARLA on port $PORT. Recent log:"
        tail -20 "$SERVER_LOG" || true
        exit 1
    fi
    echo "CARLA is listening on port $PORT."
fi

cleanup() {
    if [[ "${STARTED:-0}" == "1" ]]; then
        echo "Stopping the CARLA server started by this script."
        pkill -TERM -f "$SERVER_PATTERN" 2>/dev/null || true
        for _ in $(seq 1 30); do
            if ! port_open "$PORT"; then
                break
            fi
            sleep 1
        done
        pkill -KILL -f "$SERVER_PATTERN" 2>/dev/null || true
    fi
}
trap cleanup EXIT

"$PYTHON" "$REPO_ROOT/scripts/carla_vln_navigate.py" \
    --port "$PORT" --output-dir "$OUT_DIR" "$@"
