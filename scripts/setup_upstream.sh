#!/usr/bin/env bash
# Run from the activated ML environment; clone upstream at pinned commits.
set -euo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
upstream="$root/third_party/MapEx"
mkdir -p "$root/third_party"
if [[ ! -d "$upstream/.git" ]]; then
  git clone https://github.com/castacks/MapEx.git "$upstream"
fi
git -C "$upstream" checkout --detach 53636bd1c79153acc3c74a532837d78c926bae5e
# LaMa is pinned separately so the checkout does not depend on mutable branches.
lama="$upstream/lama"
if [[ ! -e "$lama/.git" ]]; then
  git clone https://github.com/castacks/lama.git "$lama"
fi
git -C "$lama" checkout --detach b61dcb33e063fe9586b50e2dc7b70f97d5046c1d
# Older conda compiler_compat ld is incompatible with recent Linux glibc.
export CC="${CC:-/usr/bin/gcc}" CXX="${CXX:-/usr/bin/g++}" LDSHARED="${LDSHARED:-/usr/bin/gcc -shared}"
(cd "$upstream/range_libc/pywrapper" && python setup.py build_ext --inplace)
echo 'Run: source scripts/activate_upstream.sh'
