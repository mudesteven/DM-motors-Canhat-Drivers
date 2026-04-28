#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CHANNEL="${CHANNEL:-can1}"
DURATION="${DURATION:-5}"
REFRESH_HZ="${REFRESH_HZ:-5}"
MOTOR_SPEC="${MOTOR_SPEC:-revolute_7_0:DM10010:0x01:0x11}"
RAW="${RAW:-1}"

args=(
  --channel "${CHANNEL}"
  --enable
  --duration "${DURATION}"
  --refresh-hz "${REFRESH_HZ}"
  --motor "${MOTOR_SPEC}"
)

if [[ "${RAW}" != "0" ]]; then
  args+=(--raw)
fi

exec "${SCRIPT_DIR}/dm_canhat_test.py" "${args[@]}"
