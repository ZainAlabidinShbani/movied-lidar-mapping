#!/usr/bin/env bash
set -euo pipefail

exec python3 -m raphael_lidar_bringup.record_field_bag "$@"
