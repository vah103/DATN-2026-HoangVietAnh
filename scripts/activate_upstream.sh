#!/usr/bin/env bash
# Source after activating datn-exploration.
_datn_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$_datn_root/third_party/MapEx/lama:$_datn_root/third_party/MapEx/range_libc/pywrapper:${PYTHONPATH:-}"
unset _datn_root
