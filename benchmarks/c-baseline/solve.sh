#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
corpus="${1:?usage: solve.sh solve-corpus.bin}"
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
for cc in gcc clang; do
  command -v "$cc" > /dev/null || continue
  "$cc" -O3 -march=native -ffp-contract=off -fno-math-errno -o "$out/solve-$cc" "$here/solve.c" -lm
  echo "$cc $("$cc" -dumpversion), -O3 -march=native -ffp-contract=off -fno-math-errno:"
  "$out/solve-$cc" "$corpus"
done
