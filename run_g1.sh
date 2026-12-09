#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
INTERFACE="${UNITREE_INTERFACE:-eth0}"
ROBOT="${UNITREE_ROBOT:-g1}"

# Prevent ARM64 OpenBLAS multi-thread spin deadlock (exec_blas_async_wait) under concurrent numpy threads
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1

# Wait up to 30s on boot for the robot network interface to get an IPv4 address
for _ in $(seq 1 30); do
    if ip -4 addr show dev "$INTERFACE" 2>/dev/null | grep -q 'inet '; then
        break
    fi
    sleep 1
done

exec "$SCRIPT_DIR/.venv/bin/python" "$SCRIPT_DIR/dashboard_3d.py" --robot "$ROBOT" --interface "$INTERFACE" "$@"
