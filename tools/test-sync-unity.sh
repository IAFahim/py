#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
scratch="$(mktemp -d)"
trap 'rm -rf -- "$scratch"' EXIT
fixture="$scratch/repo"
pkg="$fixture/unity/com.iafahim.py"
meta="$root/unity/com.iafahim.py/Py/Py.asmdef.meta"

snapshot() (
  cd "$pkg"
  find . -type f "$@" -exec cksum {} + | sort
)

mkdir -p "$fixture/tools" "$fixture/src/Py/Host" "$fixture/src/Py/bin" "$fixture/src/Py/obj"
cp "$root/tools/sync-unity.sh" "$fixture/tools/"
printf '<Project><PropertyGroup><PyVersion>1.2.3</PyVersion></PropertyGroup></Project>\n' > "$fixture/Directory.Build.props"
printf '{"version": "1.0.0"}\n' > "$scratch/package.json"
for name in Py Py.Character Py.Vehicles; do
  mkdir -p "$fixture/src/$name" "$pkg/$name"
  printf 'class SharedSource { }\n' > "$fixture/src/$name/SharedSource.cs"
  printf 'class OldSource { }\n' > "$pkg/$name/SharedSource.cs"
  cp "$meta" "$pkg/$name/SharedSource.cs.meta"
done
cp "$scratch/package.json" "$pkg/package.json"
mkdir -p "$pkg/Py/Host"
printf 'class UnityHost { }\n' > "$pkg/Py/Host/HostOnly.cs"
printf 'class PortableHost { }\n' > "$fixture/src/Py/Host/PortableOnly.cs"
cp "$meta" "$pkg/Py/Host/HostOnly.cs.meta"
printf 'class Generated { }\n' > "$fixture/src/Py/bin/Build.cs"
printf 'class Generated { }\n' > "$fixture/src/Py/obj/Build.cs"
printf 'class RetiredSource { }\n' > "$pkg/Py/Retired.cs"
snapshot -name '*.meta' > "$scratch/meta.before"

bash "$fixture/tools/sync-unity.sh"
for name in Py Py.Character Py.Vehicles; do
  cmp "$fixture/src/$name/SharedSource.cs" "$pkg/$name/SharedSource.cs"
done
test ! -e "$pkg/Py/Retired.cs"
test ! -e "$pkg/Py/Host/PortableOnly.cs"
test ! -e "$pkg/Py/bin"
test ! -e "$pkg/Py/obj"
grep -Fxq 'class UnityHost { }' "$pkg/Py/Host/HostOnly.cs"
grep -Fq '"version": "1.2.3"' "$pkg/package.json"
snapshot -name '*.meta' > "$scratch/meta.after"
cmp "$scratch/meta.before" "$scratch/meta.after"
snapshot > "$scratch/first"
bash "$fixture/tools/sync-unity.sh"
snapshot > "$scratch/second"
cmp "$scratch/first" "$scratch/second"

printf 'class SourceChanged { }\n' > "$fixture/src/Py/SharedSource.cs"
printf '<Project><PropertyGroup><PyVersion>2.0.0</PyVersion></PropertyGroup></Project>\n' > "$fixture/Directory.Build.props"
printf 'class RetiredSource { }\n' > "$pkg/Py.Character/Retired.cs"
printf 'class ImportedSource { }\n' > "$pkg/Py.Vehicles/Imported Source.cs"
cp "$meta" "$pkg/Py.Vehicles/Imported Source.cs.meta"
snapshot > "$scratch/blocked.before"
status=0
bash "$fixture/tools/sync-unity.sh" > "$scratch/blocked.log" 2>&1 || status=$?
if [ "$status" -ne 1 ]; then
  printf 'Stale imported source should stop the sync with status 1, got %s.\n' "$status" >&2
  exit 1
fi
grep -Fq 'Py.Vehicles/Imported Source.cs' "$scratch/blocked.log"
grep -Fq 'Move or remove this asset through Unity' "$scratch/blocked.log"
snapshot > "$scratch/blocked.after"
cmp "$scratch/blocked.before" "$scratch/blocked.after"

mv "$fixture/src/Py.Vehicles" "$scratch/missing-source"
status=0
bash "$fixture/tools/sync-unity.sh" > "$scratch/missing.log" 2>&1 || status=$?
test "$status" -eq 1
grep -Fq 'src/Py.Vehicles' "$scratch/missing.log"
snapshot > "$scratch/missing.after"
cmp "$scratch/blocked.before" "$scratch/missing.after"

printf '%s\n' 'Unity mirrors are idempotent, preserve metadata and Host sources, and reject stale imported sources before writing.'
