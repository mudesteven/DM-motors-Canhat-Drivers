#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

CHANNEL="${CHANNEL:-can1}"
MOTOR_ID="${MOTOR_ID:-0x01}"

exec "${SCRIPT_DIR}/disable_dm_motors.py" --channel "${CHANNEL}" --motor-id "${MOTOR_ID}"
