#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
pkg="$root/unity/com.iafahim.py"
version="$(sed -n 's:.*<PyVersion>\(.*\)</PyVersion>.*:\1:p' "$root/Directory.Build.props")"

asmdef() {
  local name="$1" refs="$2" free="$3"
  cat <<JSON
{
    "name": "$name",
    "rootNamespace": "$name",
    "references": [$refs],
    "includePlatforms": [],
    "excludePlatforms": [],
    "allowUnsafeCode": true,
    "overrideReferences": false,
    "precompiledReferences": [],
    "autoReferenced": true,
    "defineConstraints": [],
    "versionDefines": [],
    "noEngineReferences": $free
}
JSON
}

sync() {
  local name="$1" refs="$2" free="$3"
  local src="$root/src/$name" dst="$pkg/$name"
  mkdir -p "$dst"
  local expected
  expected="$(cd "$src" && find . -name '*.cs' -not -path './bin/*' -not -path './obj/*' -not -path './Host/*' | sed 's:^\./::' | sort)"
  while IFS= read -r f; do
    [ -z "$f" ] && continue
    mkdir -p "$dst/$(dirname "$f")"
    cp "$src/$f" "$dst/$f"
  done <<< "$expected"
  (cd "$dst" && find . -name '*.cs' -not -path './Host/*' | sed 's:^\./::' | sort) | while IFS= read -r f; do
    [ -z "$f" ] && continue
    if ! printf '%s\n' "$expected" | grep -qxF "$f"; then
      rm -f "$dst/$f" "$dst/$f.meta"
    fi
  done
  asmdef "$name" "$refs" "$free" > "$dst/$name.asmdef"
  printf -- '-nullable:enable\n' > "$dst/csc.rsp"
}

sync Py '"Unity.Burst", "Unity.Collections"' false
sync Py.Character '"Py"' true
sync Py.Vehicles '"Py"' true

sed -i "s/\"version\": \"[^\"]*\"/\"version\": \"$version\"/" "$pkg/package.json"
