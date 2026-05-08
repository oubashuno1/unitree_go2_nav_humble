#!/usr/bin/env bash
set -e
DOMAIN_ID="${1:-0}"
IFACE="${2:-ens33}"
TOPIC="${3:-rt/sportmodestate}"
exec "$(dirname "$0")/unitree_b2_state_sim" "${DOMAIN_ID}" "${IFACE}" "${TOPIC}"
