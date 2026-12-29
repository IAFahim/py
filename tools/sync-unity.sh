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

owned_sources() (
  cd "$1" || exit 1
  shift
  find . -name '*.cs' -not -path './Host/*' "$@" | sed 's:^\./::' | sort
)

sync() {
  local mode="$1" name="$2" refs="$3" free="$4"
  local src="$root/src/$name" dst="$pkg/$name"
  local expected actual stale='' f
  expected="$(owned_sources "$src" -not -path './bin/*' -not -path './obj/*')"
  if [ -d "$dst" ]; then
    actual="$(owned_sources "$dst")"
    stale="$(comm -23 <(printf '%s\n' "$actual") <(printf '%s\n' "$expected"))"
  fi
  while IFS= read -r f; do
    [ -z "$f" ] && continue
    if [ -e "$dst/$f.meta" ] || [ -L "$dst/$f.meta" ]; then
      printf 'sync-unity: stale imported source: %s\n' "$dst/$f" >&2
      printf 'Move or remove this asset through Unity, then rerun tools/sync-unity.sh.\n' >&2
      return 1
    fi
  done <<< "$stale"
  if [ "$mode" = check ]; then return 0; fi

  mkdir -p "$dst"
  while IFS= read -r f; do
    [ -z "$f" ] && continue
    mkdir -p "$dst/$(dirname "$f")"
    cp "$src/$f" "$dst/$f"
  done <<< "$expected"
  while IFS= read -r f; do
    [ -z "$f" ] && continue
    rm -f "$dst/$f"
  done <<< "$stale"
  asmdef "$name" "$refs" "$free" > "$dst/$name.asmdef"
  printf -- '-nullable:enable\n' > "$dst/csc.rsp"
}

sync_all() {
  local mode="$1"
  sync "$mode" Py '"Unity.Burst", "Unity.Collections"' false
  sync "$mode" Py.Character '"Py"' true
  sync "$mode" Py.Vehicles '"Py"' true
}

sync_all check
sync_all apply

sed -i "s/\"version\": \"[^\"]*\"/\"version\": \"$version\"/" "$pkg/package.json"
