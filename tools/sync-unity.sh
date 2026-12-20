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
  local src="$root/src/$name" dst="$pkg/Runtime/$name"
  mkdir -p "$dst"
  find "$dst" -mindepth 1 -maxdepth 1 -not -name Host -exec rm -rf {} +
  (cd "$src" && find . -name '*.cs' -not -path './bin/*' -not -path './obj/*' -not -path './Host/*' | sort) | while read -r f; do
    mkdir -p "$dst/$(dirname "$f")"
    cp "$src/$f" "$dst/$f"
  done
  asmdef "$name" "$refs" "$free" > "$dst/$name.asmdef"
  printf -- '-nullable:enable\n' > "$dst/csc.rsp"
}

sync Py '"Unity.Burst", "Unity.Collections"' false
sync Py.Character '"Py"' true
sync Py.Vehicles '"Py"' true

sed -i "s/\"version\": \"[^\"]*\"/\"version\": \"$version\"/" "$pkg/package.json"

meta() {
  local path="$1" rel="$2"
  local guid
  guid="$(printf '%s' "com.iafahim.py/$rel" | md5sum | cut -c1-32)"
  if [ "$rel" = "studio-demos.json" ]; then guid=83d67e98b39ae01ebbce582fb50daf8b; fi
  {
    printf 'fileFormatVersion: 2\nguid: %s\n' "$guid"
    if [ -d "$path" ]; then
      printf 'folderAsset: yes\nDefaultImporter:\n  externalObjects: {}\n'
    else
      case "$path" in
        *.cs) printf 'MonoImporter:\n  externalObjects: {}\n  serializedVersion: 2\n  defaultReferences: []\n  executionOrder: 0\n  icon: {instanceID: 0}\n' ;;
        *.asmdef) printf 'AssemblyDefinitionImporter:\n  externalObjects: {}\n' ;;
        */package.json) printf 'PackageManifestImporter:\n  externalObjects: {}\n' ;;
        *.md|*.json) printf 'TextScriptImporter:\n  externalObjects: {}\n' ;;
        *) printf 'DefaultImporter:\n  externalObjects: {}\n' ;;
      esac
    fi
    printf '  userData: \n  assetBundleName: \n  assetBundleVariant: \n'
  } > "$path.meta"
}

find "$pkg" -name '*.meta' -delete
(cd "$pkg" && find . -mindepth 1 -not -name '*.meta' -not -name '*.gen.csproj' -not -name '*.gen.props' -not -path './Samples~' | sed 's:^\./::' | sort) | while read -r rel; do
  meta "$pkg/$rel" "$rel"
done
