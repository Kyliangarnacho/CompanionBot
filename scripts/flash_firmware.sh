#!/usr/bin/env bash
set -euo pipefail
companionbot_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$companionbot_root/.venv/bin/python" "$companionbot_root/tools/embedded/flash_firmware.py" "$@"
