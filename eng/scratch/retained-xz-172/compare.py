#!/usr/bin/env python3
import base64
import hashlib
import json
import os
import re
import shlex
import shutil
import signal
import stat
import subprocess
import sys
import tarfile
import time
import zipfile
from pathlib import Path

BRANCH = "ci/172-xz-census-e526-09acc"
REPO = "IAFahim/py"
HELP = "eng/scratch/retained-xz-172"
MANIFEST_SHA = "ed10cc51a991b46a3f04e0081fc90009c120c71e48607db8c6a3569bf5163546"
PARENT = "e5268b3b5f3ec9ec8e93e2e3e1ae9ad4541bd0f0"
PARENT_TREE = "59ce98cfe74ad1cb44efdc6c689e2b4bc050a104"
PRODUCT = "src/Py/World/World.Rays.cs"
MICRO = "benchmarks/Py.Micro"
CORE = "src/Py"
G = 1024**3
M = 1024**2
MIN_ACTIVE = 4718592
MIN_START = 5100001
END = {"Z", "X", "x"}
BUSY = re.compile(r"(dotnet.*|msbuild.*|vstest.*|testhost.*|vbcscompiler.*|unity.*|godot.*|blender.*|benchmark.*|ffmpeg|ninja|clang.*|gcc.*|g\+\+.*|cc1.*|mono(?:-sgen)?|csc|mcs|Py\.Micro)", re.I)
PAYLOADS = {
    "World.Rays-observed.cs.txt", "World.XzCensus.cs.txt", "Census-observed.cs.txt",
    "Census-stock.cs.txt", "Scene.cs.txt", "Py.Micro.csproj.txt"
}
PHASE = "admission"
EVIDENCE = None
OWNER = None
OWNER_SHA = None
WORK = None
AFFINITY = None
DEVICES = None
PENDING = []
BASE_ENV = None


class Hold(Exception):
    pass


def need(ok, reason):
    if not ok:
        raise Hold(reason)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def canon(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def unique(pairs):
    result = {}
    for k, v in pairs:
        need(k not in result, "duplicate-json-key")
        result[k] = v
    return result


def parse(data):
    return json.loads(data, object_pairs_hook=unique, parse_constant=lambda _: (_ for _ in ()).throw(Hold("nonfinite-json")))


def row(data):
    return [len(data), hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest(), sha(data)]


def regular(path):
    need(path.is_file() and not path.is_symlink() and path.resolve() == path, "nonregular-artifact")
    return path.read_bytes()


def save(path, data):
    with path.open("xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


def evidence_owner():
    need(EVIDENCE is not None and OWNER is not None and OWNER_SHA is not None
         and EVIDENCE.is_dir() and not EVIDENCE.is_symlink() and EVIDENCE.resolve() == EVIDENCE,
         "result-root-owner")
    st = EVIDENCE.stat()
    need([st.st_dev, st.st_ino] == OWNER["directory"] and sha(regular(EVIDENCE / "owner.json")) == OWNER_SHA,
         "result-root-identity")


def receipt(path, value):
    if EVIDENCE is not None and path.parent == EVIDENCE:
        evidence_owner()
    save(path, canon(value) + b"\n")


def stage(name):
    global PHASE
    need(re.fullmatch(r"[a-z0-9-]+", name) is not None, "phase-name")
    PHASE = name
    print("STAGE " + name, flush=True)


def interrupted(number, _):
    if not PENDING:
        PENDING.append(number)


def safe_profile():
    allowed = {
        "DOTNET_NOLOGO": {"1"}, "DOTNET_CLI_TELEMETRY_OPTOUT": {"1"},
        "DOTNET_SKIP_FIRST_TIME_EXPERIENCE": {"1"}, "DOTNET_MULTILEVEL_LOOKUP": {"0"},
        "DOTNET_ROOT": {"/usr/share/dotnet", "/opt/dotnet"},
        "DOTNET_ROOT_X64": {"/usr/share/dotnet", "/opt/dotnet"},
        "DOTNET_INSTALL_DIR": {"/usr/share/dotnet", "/opt/dotnet"}
    }
    for key, value in os.environ.items():
        k = key.upper()
        if k.startswith("DOTNET_"):
            need(key == k and k in allowed and value in allowed[k], "unexpected-dotnet-environment")
        need(not k.startswith(("COMPLUS_", "COREHOST_", "MSBUILD", "NUGETPACKAGESOURCECREDENTIALS_")),
             "unexpected-runtime-build-environment")
        need(k not in {"LD_PRELOAD", "LD_AUDIT", "LD_LIBRARY_PATH", "RESTORESOURCES", "RESTOREADDITIONALPROJECTSOURCES",
                       "RESTORECONFIGFILE", "VSS_NUGET_EXTERNAL_FEED_ENDPOINTS", "ARTIFACTS_CREDENTIALPROVIDER_FEED_ENDPOINTS",
                       "PY172_XZ_SOURCE_OVERRIDE"}, "unexpected-host-override")


def env_for(home, sdk=None, cache=None, trace=None):
    e = {
        "PATH": "/usr/bin:/bin", "HOME": str(home), "LC_ALL": "C",
        "GIT_CONFIG_NOSYSTEM": "1", "GIT_CONFIG_GLOBAL": "/dev/null",
        "GIT_TERMINAL_PROMPT": "0", "GIT_CONFIG_COUNT": "0"
    }
    if sdk is not None:
        e.update({
            "PATH": str(sdk) + ":/usr/bin:/bin", "DOTNET_ROOT": str(sdk), "DOTNET_ROOT_X64": str(sdk),
            "DOTNET_CLI_HOME": str(home / "cli"), "DOTNET_NOLOGO": "1", "DOTNET_CLI_TELEMETRY_OPTOUT": "1",
            "DOTNET_SKIP_FIRST_TIME_EXPERIENCE": "1", "DOTNET_MULTILEVEL_LOOKUP": "0",
            "DOTNET_CLI_UI_LANGUAGE": "en-US", "MSBUILDDISABLENODEREUSE": "1",
            "NUGET_PACKAGES": str(cache), "NUGET_HTTP_CACHE_PATH": str(home / "http"),
            "NUGET_SCRATCH": str(home / "scratch"), "TMPDIR": str(home / "temp"), "CI": "true"
        })
    if trace is not None:
        e["COREHOST_TRACE"] = "1"
        e["COREHOST_TRACEFILE"] = str(trace)
    return e


def proc_info(pid):
    try:
        s = (Path("/proc") / str(pid) / "stat").read_text()
    except (FileNotFoundError, ProcessLookupError):
        return None
    i = s.rfind(")")
    a = s[i + 2:].split()
    need(i > 0 and s[i + 1:i + 2] == " " and len(a) > 19, "proc-stat")
    j = s.find("(")
    need(0 < j < i, "proc-comm")
    return (a[0], int(a[1]), int(a[2]), int(a[3]), int(a[19]), s[j + 1:i])


def owned(info, pid, start):
    return (info is not None and start is not None and pid > 1
            and pid != os.getpgrp() and pid != os.getsid(0)
            and info[1] == os.getpid() and info[2] == info[3] == pid and info[4] == start)


def census(pid=None):
    group = []
    other = []
    busy = []
    seen = 0
    for path in Path("/proc").iterdir():
        if not path.name.isdecimal():
            continue
        i = int(path.name)
        p = proc_info(i)
        if p is None:
            continue
        seen += 1
        if p[0] in END:
            continue
        if pid is not None and p[3] == pid:
            if p[2] == pid:
                group.append(i)
            else:
                other.append(i)
        elif BUSY.fullmatch(p[5]):
            busy.append(p[5])
    need(seen > 0, "empty-process-census")
    return sorted(group), sorted(other), sorted(busy)


def resources(repo, temp, pid=None, start=None, launch=False):
    need(AFFINITY == tuple(sorted(os.sched_getaffinity(0))), "host-affinity-changed")
    need(DEVICES == (repo.stat().st_dev, temp.stat().st_dev) and temp.resolve() == temp and os.access(temp, os.W_OK),
         "host-stage-device")
    if pid is not None:
        need(owned(proc_info(pid), pid, start), "owned-process-lost")
    g, o, b = census(pid)
    if pid is not None:
        need(owned(proc_info(pid), pid, start), "owned-process-changed")
    need(not o and not b, "outside-process-or-session")
    mem = re.search(r"^MemAvailable:\s+(\d+) kB$", Path("/proc/meminfo").read_text(), re.M)
    need(mem is not None, "memory-observation")
    mem = int(mem[1])
    ws = shutil.disk_usage(repo).free
    scratch = shutil.disk_usage(temp).free
    need(mem >= (MIN_START if launch else MIN_ACTIVE) and ws > 8 * G and scratch > G + 64 * M,
         "resource-admission")
    return {"memKiB": mem, "workspaceFree": ws, "scratchFree": scratch, "ownLive": len(g)}


def finish_group(proc, start):
    for _ in range(2):
        p = proc_info(proc.pid)
        need(owned(p, proc.pid, start), "leader-identity")
        group, other, _ = census(proc.pid)
        need(not other, "escaped-session-group")
        if p[0] not in END or group:
            return False
    p = proc_info(proc.pid)
    need(owned(p, proc.pid, start) and p[0] in END, "terminal-leader-identity")
    proc.wait(timeout=1)
    return True


def stop_owned(proc, start):
    if proc is None:
        return True
    if proc.returncode is not None:
        return True
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            if finish_group(proc, start):
                return True
        except Exception:
            pass
        if not owned(proc_info(proc.pid), proc.pid, start):
            return False
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass
        except OSError:
            return False
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            try:
                if finish_group(proc, start):
                    return True
            except Exception:
                pass
            if not owned(proc_info(proc.pid), proc.pid, start):
                return False
            time.sleep(.1)
    try:
        return finish_group(proc, start)
    except Exception:
        return False


def run_command(name, argv, cwd, env, repo, temp, timeout=300):
    stage(name)
    evidence_owner()
    need(signal.getsignal(signal.SIGCHLD) == signal.SIG_DFL and not PENDING, "signal-admission")
    out = EVIDENCE / (name + ".stdout")
    err = EVIDENCE / (name + ".stderr")
    proc = None
    start = None
    minima = None
    active_minima = None
    samples = 0
    active_samples = 0
    try:
        with out.open("xb") as stdout, err.open("xb") as stderr:
            pre = resources(repo, temp, launch=True)
            command_path = EVIDENCE / (name + ".command.json")
            command_record = {"argv": list(map(str, argv)), "admission": pre}
            receipt(command_path, command_record)
            command_sha = sha(regular(command_path))
            pre = resources(repo, temp, launch=True)
            need(not PENDING, "interrupted-before-launch")
            deadline = time.monotonic() + timeout
            proc = subprocess.Popen(list(map(str, argv)), cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                    stdout=stdout, stderr=stderr, start_new_session=True)
            found = proc_info(proc.pid)
            need(found is not None, "missing-child-leader")
            start = found[4]
            need(owned(found, proc.pid, start), "bad-child-leader")
            last_check = time.monotonic()
            while True:
                now = time.monotonic()
                need(not PENDING and now < deadline and now - last_check <= 2.0, "command-guard-deadline")
                snap = resources(repo, temp, proc.pid, start)
                samples += 1
                if minima is None:
                    minima = {k: snap[k] for k in ("memKiB", "workspaceFree", "scratchFree")}
                else:
                    minima = {k: min(minima[k], snap[k]) for k in minima}
                live, other, _ = census(proc.pid)
                need(not other and owned(proc_info(proc.pid), proc.pid, start), "owned-sample-identity")
                if snap["ownLive"] > 0 and live:
                    active_samples += 1
                    if active_minima is None:
                        active_minima = {k: snap[k] for k in minima}
                    else:
                        active_minima = {k: min(active_minima[k], snap[k]) for k in active_minima}
                now = time.monotonic()
                need(not PENDING and now < deadline and now - last_check <= 2.0, "command-scan-deadline")
                if finish_group(proc, start):
                    need(not PENDING and time.monotonic() < deadline and time.monotonic() - last_check <= 2.0,
                         "command-terminal-deadline")
                    break
                last_check = now
                time.sleep(.25)
            stdout.flush()
            stderr.flush()
            os.fsync(stdout.fileno())
            os.fsync(stderr.fileno())
        post = resources(repo, temp)
        need(not PENDING, "interrupted-after-launch")
        if name in ("stock-build", "observed-build", "stock-execute", "observed-execute"):
            need(active_samples > 0, "missing-active-managed-sample")
        result = {"exit": proc.returncode, "terminalGroupEmpty": True, "samples": samples, "minimum": minima,
                  "activeSamples": active_samples, "activeMinimum": active_minima, "launchAdmission": pre, "post": post,
                  "commandSHA256": command_sha, "stdoutSHA256": sha(regular(out)), "stderrSHA256": sha(regular(err))}
        need(sha(regular(command_path)) == command_sha and parse(regular(command_path)) == command_record,
             "command-argv-custody")
        receipt(EVIDENCE / (name + ".result.json"), result)
        need(proc.returncode == 0, "command-exit")
        return result
    except BaseException:
        resolved = False
        try:
            resolved = stop_owned(proc, start)
        except BaseException:
            pass
        if not resolved:
            try:
                receipt(EVIDENCE / (name + ".unresolved.json"), {"status": "HOLD", "ownedGroupTerminal": False})
                print("HOLD unresolved owned session", flush=True)
            finally:
                os._exit(79)
        raise


def git_read(repo, *args, data=None):
    p = subprocess.run(["/usr/bin/git", "-C", str(repo), *args], env=BASE_ENV,
                       input=data, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
    need(p.returncode == 0, "git-read")
    return p.stdout


def normalized_path(path):
    p = Path(path)
    need(not p.is_absolute() and all(x not in ("", ".", "..") for x in path.split("/")), "unsafe-source-path")
    return p


def core_tree(repo, ref):
    data = git_read(repo, "ls-tree", "-r", "-z", "--full-tree", ref, "--",
                    "Directory.Build.props", "Directory.Build.targets", "src/Py")
    result = {}
    for line in data.split(b"\0"):
        if not line:
            continue
        lhs, name = line.split(b"\t")
        mode, typ, oid = lhs.decode().split()
        path = name.decode()
        normalized_path(path)
        need(mode == "100644" and typ == "blob" and path not in result, "source-leaf-shape")
        need(path in ("Directory.Build.props", "Directory.Build.targets") or path.startswith("src/Py/"),
             "source-leaf-boundary")
        result[path] = oid
    return result


def blob_tree(rows):
    root = {}
    for name, rec in rows.items():
        parts = normalized_path(name).parts
        d = root
        for p in parts[:-1]:
            d = d.setdefault(p, {})
        need(parts[-1] not in d, "source-path-duplicate")
        d[parts[-1]] = rec[1]

    def visit(node):
        out = b""
        for key, value in sorted(node.items(), key=lambda item: item[0].encode() + (b"/" if isinstance(item[1], dict) else b"")):
            mode = "40000" if isinstance(value, dict) else "100644"
            oid = visit(value) if isinstance(value, dict) else value
            out += (mode + " " + key).encode() + b"\0" + bytes.fromhex(oid)
        return hashlib.sha1(b"tree " + str(len(out)).encode() + b"\0" + out).hexdigest()

    return {"tree": visit(root), "count": len(rows), "bytes": sum(x[0] for x in rows.values())}


def joined_core(repo, m):
    maps = {}
    for key, r in m["refs"].items():
        need(git_read(repo, "rev-parse", r["commit"] + "^{tree}").decode().strip() == r["tree"], "commit-tree")
        maps[key] = core_tree(repo, r["commit"])
    need(set(maps["base"]) == set(maps["main"]) == set(maps["head"]) == set(m["core"]), "core-path-set")
    selected = {}
    for p, rec in m["core"].items():
        common, main, head = (maps[k][p] for k in ("base", "main", "head"))
        need(main == common or head == common or main == head, "core-threeway-conflict")
        oid = head if main == common else main
        need(oid == rec[1], "core-threeway-identity")
        selected[p] = oid
    paths = sorted(selected)
    data = git_read(repo, "cat-file", "--batch", data=("\n".join(selected[p] for p in paths) + "\n").encode())
    off = 0
    blobs = {}
    for p in paths:
        end = data.index(b"\n", off)
        oid, typ, size = data[off:end].decode().split()
        n = int(size)
        off = end + 1
        raw = data[off:off + n]
        need(oid == selected[p] and typ == "blob" and data[off + n:off + n + 1] == b"\n",
             "cat-file-object")
        need(row(raw) == m["core"][p], "cat-file-byte-identity")
        blobs[p] = raw
        off += n + 1
    need(off == len(data) and blob_tree(m["core"]) == m["publicCore"], "public-core-tree")
    return blobs


def arm_blobs(stock, payload, observed):
    files = dict(stock)
    files[MICRO + "/Scene.cs"] = payload["Scene.cs.txt"]
    files[MICRO + "/Py.Micro.csproj"] = payload["Py.Micro.csproj.txt"]
    files[MICRO + "/Census.cs"] = payload["Census-observed.cs.txt" if observed else "Census-stock.cs.txt"]
    if observed:
        files[PRODUCT] = payload["World.Rays-observed.cs.txt"]
        files[CORE + "/World/World.XzCensus.cs"] = payload["World.XzCensus.cs.txt"]
    return files


def inventory(files):
    return {p: row(b) for p, b in files.items()}


def write_sources(root, files):
    root.mkdir()
    for p, data in files.items():
        path = root / normalized_path(p)
        path.parent.mkdir(parents=True, exist_ok=True)
        save(path, data)


def verify_sources(root, rows, built=False):
    found = {}
    allowed = {CORE + "/bin", CORE + "/obj", MICRO + "/bin", MICRO + "/obj"} if built else set()
    for folder, dirs, files in os.walk(root, followlinks=False):
        base = Path(folder)
        for d in list(dirs):
            p = base / d
            need(not p.is_symlink() and p.resolve() == p, "source-directory-link")
            if p.relative_to(root).as_posix() in allowed:
                dirs.remove(d)
        for n in files:
            p = base / n
            key = p.relative_to(root).as_posix()
            found[key] = row(regular(p))
    need(found == rows, "source-custody")


def ancestor_guard(root):
    for d in (root, *root.parents):
        for n in ("Directory.Build.props", "Directory.Build.targets", "Directory.Packages.props",
                  "global.json", "Directory.Build.rsp", "MSBuild.rsp"):
            if d == root and n in ("Directory.Build.props", "Directory.Build.targets"):
                continue
            need(not (d / n).exists() and not (d / n).is_symlink(), "ancestor-build-override")

def verify_cache(cache, feed, m):
    ref = m["refPack"]
    pkg = cache / "netstandard.library.ref" / "2.1.0"
    need(cache.is_dir() and not cache.is_symlink() and list(cache.iterdir()) == [pkg.parent]
         and list(pkg.parent.iterdir()) == [pkg], "unexpected-package-cache")
    actual = {}
    for p in pkg.rglob("*"):
        need(not p.is_symlink() and p.resolve() == p and (p.is_file() or p.is_dir()), "package-cache-link")
        if p.is_file():
            actual[p.relative_to(pkg).as_posix()] = p
    archive = regular(feed / ref["name"])
    need(len(archive) == ref["bytes"] and sha(archive) == ref["sha256"], "archive-identity")
    need(base64.b64encode(hashlib.sha512(archive).digest()).decode() == ref["rawSHA512Base64"], "archive-sha512")
    with zipfile.ZipFile(feed / ref["name"]) as z:
        expected = set()
        skip = {"[Content_Types].xml", "_rels/.rels",
                "package/services/metadata/core-properties/c8c716fd6476454eb152e379a4e99ee6.psmdcp"}
        for name in z.namelist():
            if name in skip:
                continue
            target = "netstandard.library.ref.nuspec" if name == "NETStandard.Library.Ref.nuspec" else name
            normalized_path(target)
            need(target not in expected and target in actual, "package-member-missing")
            need(regular(actual[target]) == z.read(name), "package-member-content")
            expected.add(target)
    extra = {ref["name"], ref["name"] + ".sha512", ".nupkg.metadata"}
    need(set(actual) == expected | extra and len(actual) == ref["extractedFiles"], "package-cache-census")
    need(regular(actual[ref["name"]]) == archive, "package-copy")
    need(regular(actual[ref["name"] + ".sha512"]).decode() == ref["rawSHA512Base64"], "package-sha512-copy")
    meta = parse(regular(actual[".nupkg.metadata"]))
    need(meta == {"version": 2, "contentHash": ref["normalizedContentHash"], "source": str(feed)}, "package-metadata")
    return {"files": len(actual), "bytes": sum(p.stat().st_size for p in actual.values()), "archiveSHA256": ref["sha256"]}


def normalize_graph(value, mapping):
    if isinstance(value, str):
        for p, replacement in mapping.items():
            if value == p or value.startswith(p + "/"):
                return replacement + value[len(p):]
        need(not value.startswith("/"), "unbound-absolute-graph-path")
        return value
    if isinstance(value, list):
        return [normalize_graph(x, mapping) for x in value]
    if isinstance(value, dict):
        result = {}
        for k, v in value.items():
            key = normalize_graph(k, mapping)
            need(key not in result, "normalized-graph-key-collision")
            result[key] = normalize_graph(v, mapping)
        return result
    return value


def graphs(source, cache, feed, config, sdk, m):
    mapping = {str(source): "<src>", str(cache): "<cache>", str(feed): "<feed>",
               str(config): "<config>", str(sdk): "<sdk>"}
    proofs = {}
    for name, project in (("core", CORE), ("micro", MICRO)):
        p = source / project / "obj/project.assets.json"
        raw = regular(p)
        value = parse(raw)
        restore = value["project"]["restore"]
        need(value["packageFolders"] == {str(cache): {}}
             and restore["sources"] == {str(feed): {}}
             and restore["configFilePaths"] == [str(config)], "restore-source-graph")
        normalized = sha(canon(normalize_graph(value, mapping)))
        need(normalized == m["graph"][name], "normalized-restore-graph")
        proofs[name] = {"rawSHA256": sha(raw), "normalizedSHA256": normalized}
    return proofs


def warning_free(data, summary=False):
    s = data.decode("utf-8", errors="strict")
    need(not re.search(r"(?im)^.*\b(?:warning|error)\s+(?:CS|NU|MSB|IL|NETSDK|CA|SYSLIB)\d+\b", s), "build-diagnostic")
    if summary:
        for k in ("Warning", "Error"):
            rows = re.findall(r"(?m)^\s*(\d+) " + k + r"\(s\)\s*$", s)
            need(bool(rows) and set(rows) == {"0"}, "build-summary")


def csc_evidence(log, source, sdk, rows):
    csc = sdk / "sdk/10.0.403/Roslyn/bincore/csc"
    need(csc.is_file() and not csc.is_symlink(), "sdk-compiler-apphost")
    commands = []
    for line in log.decode("utf-8", errors="strict").splitlines():
        line = re.sub(r"^\s*\d+>", "", line).strip()
        if not line.startswith(str(csc) + " ") and not line.startswith('"' + str(csc) + '" '):
            continue
        cmd = shlex.split(line, posix=True)
        need(cmd[0] == str(csc), "compiler-launch")
        commands.append(cmd)
    need(len(commands) == 2, "compiler-count")
    refroot = sdk / "packs/Microsoft.NETCore.App.Ref/10.0.14/ref/net10.0"
    expected_sdk = {p.resolve() for p in refroot.glob("*.dll")}
    need(len(expected_sdk) == 167, "sdk-reference-count")
    found = {}
    for cmd in commands:
        args = cmd[1:]
        outs = [s[5:] for s in args if s.startswith("/out:")]
        need(len(outs) == 1, "compiler-out")
        name = Path(outs[0]).name
        need(name in ("Py.dll", "Py.Micro.dll") and name not in found, "compiler-out-project")
        project = CORE if name == "Py.dll" else MICRO
        project_root = source / project
        need((project_root / outs[0]).resolve() == project_root / "obj/Release/net10.0" / name, "compiler-out-path")
        sources = [s for s in args if s.endswith(".cs") and not re.match(r"^/[A-Za-z][A-Za-z0-9_-]*:", s)]
        paths = [(project_root / p).resolve() for p in sources]
        expected = {source / p for p in rows if p.startswith(project + "/") and p.endswith(".cs")}
        generated = {project_root / "obj/Release/net10.0/.NETCoreApp,Version=v10.0.AssemblyAttributes.cs",
                     project_root / "obj/Release/net10.0" / (name[:-4] + ".AssemblyInfo.cs")}
        need(len(paths) == len(set(paths)) and set(paths) == expected | generated
             and all(p.is_file() and not p.is_symlink() for p in paths), "compiler-source-census")
        refs = [s.split(":", 1)[1] for s in args if s.startswith(("/reference:", "/r:"))]
        ref_paths = [(project_root / p).resolve() for p in refs]
        wanted = set(expected_sdk)
        if project == MICRO:
            wanted.add(source / CORE / "obj/Release/net10.0/ref/Py.dll")
        need(len(ref_paths) == len(set(ref_paths)) and set(ref_paths) == wanted
             and all(p.is_file() for p in ref_paths), "compiler-reference-census")
        for a in args:
            if a.startswith("/analyzer:"):
                p = Path(a.split(":", 1)[1]).resolve()
                need(p.is_relative_to(sdk) and p.is_file(), "compiler-analyzer-origin")
            if a.startswith("/embed:"):
                p = (project_root / a.split(":", 1)[1]).resolve()
                need(p in expected | generated, "compiler-embedded-source")
            need(not a.startswith("@") and not a.startswith("/additionalfile:"), "unexpected-compiler-extra")
        need("/unsafe+" in args and "/warnaserror+" in args and "/optimize+" in args, "compiler-profile")
        found[name] = {"sourceFiles": len(paths), "references": len(ref_paths),
                       "argvSHA256": sha(canon(cmd)), "generated": {p.name: sha(regular(p)) for p in sorted(generated)}}
    need(set(found) == {"Py.dll", "Py.Micro.dll"}, "compiler-project-census")
    return found


def carriers(source, m):
    core = source / CORE / "bin/Release/net10.0"
    micro = source / MICRO / "bin/Release/net10.0"
    expected_core = {"Py.dll", "Py.pdb", "Py.deps.json"}
    expected_micro = {"Py.Micro", "Py.Micro.dll", "Py.Micro.pdb", "Py.Micro.deps.json",
                      "Py.Micro.runtimeconfig.json", "Py.dll", "Py.pdb"}
    need({p.name for p in core.iterdir()} == expected_core and {p.name for p in micro.iterdir()} == expected_micro,
         "carrier-inventory")
    for name in ("Py.dll", "Py.pdb"):
        need(regular(core / name) == regular(micro / name), "copied-core-carrier")
    deps = parse(regular(micro / "Py.Micro.deps.json"))
    runtime = parse(regular(micro / "Py.Micro.runtimeconfig.json"))
    need(sha(canon(deps)) == m["graph"]["deps"] and sha(canon(runtime)) == m["graph"]["runtimeconfig"],
         "runtime-dependency-graph")
    proof = {}
    for p in sorted([*core.iterdir(), *micro.iterdir()]):
        proof[p.relative_to(source).as_posix()] = row(regular(p))
    return proof


def loaded(trace, source, sdk):
    s = regular(trace).decode("utf-8", errors="strict")
    micro = source / MICRO / "bin/Release/net10.0"
    entries = re.findall(r"(?m)^\s*Adding tpa entry:\s*(.+?), AssemblyVersion: [^\r\n]*?, FileVersion: [^\r\n]*$", s)
    for name in ("Py.dll", "Py.Micro.dll"):
        hits = [p for p in entries if Path(p).name == name]
        need(hits == [str(micro / name)], "loaded-assembly-path")
    runtime = sdk / "shared/Microsoft.NETCore.App/10.0.14"
    expected = "CoreCLR path = '" + str(runtime / "libcoreclr.so") + "', CoreCLR dir = '" + str(runtime) + "/'"
    need(s.count(expected) == 1 and s.count("--- Invoked hostpolicy [version: 10.0.14 @Commit:") == 1,
         "loaded-runtime")
    return {"traceSHA256": sha(regular(trace)), "runtime": "10.0.14", "loadedAssemblies": ["Py.dll", "Py.Micro.dll"]}


COUNT_KEYS = {"Nodes", "FullMiss", "HorizontalMiss", "OrderedMiss", "UnorderedY", "NaiveFalsePrune"}


def counters(v):
    need(type(v) is dict and set(v) == COUNT_KEYS and all(type(n) is int and 0 <= n < 2**63 for n in v.values()),
         "census-counter-shape")
    n, f, h, o, y, b = (v[k] for k in ("Nodes", "FullMiss", "HorizontalMiss", "OrderedMiss", "UnorderedY", "NaiveFalsePrune"))
    need(f <= n and h <= n and o <= f and o + y == h and b <= y and b <= n - f
         and o + y - b <= f, "census-counter-invariant")
    return n


def judged(stdout, observed, m):
    lines = stdout.decode("utf-8", errors="strict").splitlines()
    need(len(lines) == 6 and all(line and line == line.strip() for line in lines), "census-row-count")
    result = []
    for line, (width, ground, short) in zip(lines, m["expectedOrder"]):
        v = parse(line)
        base = {"width", "ground", "rays", "fingerprint"}
        specific = {"expectShort", "root", "inner"} if observed else {"shortCohort", "instrumented"}
        k = "expectShort" if observed else "shortCohort"
        need(type(v) is dict and set(v) == base | specific and type(v["width"]) is int and v["width"] == width
             and v["ground"] is ground and v[k] is short and type(v["rays"]) is int and v["rays"] == 1024
             and v["fingerprint"] == m["frozen"]["wheel" if ground else "mixed"], "census-row-identity")
        if observed:
            r = counters(v["root"])
            i = counters(v["inner"])
            need((r == 1024 and i > 0) if short else (r == 0 and i == 0), "census-route")
        else:
            need(v["instrumented"] is False, "stock-counter-credit")
        result.append(v)
    return result


def parser_controls(m):
    def c(n):
        return {"Nodes": n, "FullMiss": n, "HorizontalMiss": n, "OrderedMiss": n,
                "UnorderedY": 0, "NaiveFalsePrune": 0}
    def rows(observed):
        r = []
        for width, ground, short in m["expectedOrder"]:
            v = {"width": width, "ground": ground, "rays": 1024, "fingerprint": m["frozen"]["wheel" if ground else "mixed"]}
            if observed:
                v.update({"expectShort": short, "root": c(1024 if short else 0), "inner": c(1 if short else 0)})
            else:
                v.update({"shortCohort": short, "instrumented": False})
            r.append(v)
        return r

    def enc(r):
        return b"".join(canon(v) + b"\n" for v in r)

    need(len(judged(enc(rows(False)), False, m)) == 6 and len(judged(enc(rows(True)), True, m)) == 6, "parser-positive")
    cases = []
    a = rows(True); a.pop(); cases.append((a, True))
    a = rows(True); a[4] = a[3]; cases.append((a, True))
    a = rows(True); a[0]["root"] = c(1); cases.append((a, True))
    a = rows(True); a[2]["root"] = c(1023); cases.append((a, True))
    a = rows(True); a[2]["inner"] = c(0); cases.append((a, True))
    a = rows(True); a[2]["inner"]["OrderedMiss"] = 0; cases.append((a, True))
    a = rows(True); a[2]["root"]["Nodes"] = True; cases.append((a, True))
    a = rows(True); a[2]["root"]["NaiveFalsePrune"] = 1; cases.append((a, True))
    a = rows(True); a[2]["fingerprint"] = "0" * 64; cases.append((a, True))
    a = rows(True); a[2]["elapsed"] = 0; cases.append((a, True))
    a = rows(False); a[2]["instrumented"] = True; cases.append((a, False))
    a = rows(False); a[2]["root"] = c(0); cases.append((a, False))
    for r, mode in cases:
        try:
            judged(enc(r), mode, m)
        except Hold:
            continue
        raise Hold("parser-negative")
    return {"syntheticPositive": 2, "syntheticRejected": len(cases), "actualRows": 0}

def setup_dirs(home, cache=None):
    home.mkdir()
    if cache is not None:
        cache.mkdir()
        for sub in ("cli", "http", "scratch", "temp"):
            (home / sub).mkdir()


def exact_payload(m, helper):
    need(set(m["payloads"]) == PAYLOADS, "payload-names")
    files = {}
    for name, expected in m["payloads"].items():
        b = regular(helper / name)
        need(row(b) == expected, "payload-bytes")
        files[name] = b
    hook = b"#if NET\n                    ObserveXzCensus(node, code, above, below, inv, max, mask);\n#endif\n"
    obs = files["World.Rays-observed.cs.txt"]
    need(obs.count(hook) == 1 and row(obs.replace(hook, b"", 1)) == m["privateRay"], "observed-ray-source")
    driver = files["Census-observed.cs.txt"]
    stock = files["Census-stock.cs.txt"]
    start = driver.index(b"    static object Row(World.XzNodeCensus value)")
    end = driver.index(b"    void Census(", start)
    a = (b"        (World.XzNodeCensus Root, World.XzNodeCensus Inner) census = default;\n"
         b"        World.BeginXzCensus();\n"
         b"        try { CastRays(); }\n"
         b"        finally { census = World.EndXzCensus(); }\n"
         b"        if (census.Root.Nodes != (expectShort ? Rays : 0) ||\n"
         b"            (expectShort ? census.Inner.Nodes <= 0 : census.Inner.Nodes != 0))\n"
         b"            throw new InvalidOperationException(\"XZ_CENSUS_WRONG_RETAINED_ROUTE\");")
    b = (b"            width, ground, expectShort, rays = Rays, fingerprint,\n"
         b"            root = Row(census.Root), inner = Row(census.Inner)")
    derived = (driver[:start] + driver[end:]).replace(a, b"        CastRays();", 1).replace(
        b, b"            width, ground, shortCohort = expectShort, rays = Rays, fingerprint, instrumented = false", 1)
    need(a in driver and b in driver and stock == derived, "stock-driver-delta")
    return files


def prove_command(name, proof):
    need(parse(regular(EVIDENCE / (name + ".result.json"))) == proof
         and sha(regular(EVIDENCE / (name + ".command.json"))) == proof["commandSHA256"], "command-receipt-custody")
    for k in ("stdout", "stderr"):
        need(sha(regular(EVIDENCE / (name + "." + k))) == proof[k + "SHA256"], "command-log-custody")
    need(proof["exit"] == 0 and proof["terminalGroupEmpty"] is True and proof["samples"] > 0, "command-terminal")
    if name in ("stock-build", "observed-build", "stock-execute", "observed-execute"):
        need(proof["activeSamples"] > 0 and proof["activeMinimum"]["memKiB"] >= MIN_ACTIVE,
             "command-active-custody")


def arm(name, data, m, sdk, feed, config, repo, temp):
    root = WORK / name
    root.mkdir()
    source = root / "source"
    cache = root / "nuget"
    home = root / "home"
    expected = inventory(data)
    need(blob_tree(expected) == m["arms"][name], "arm-tree")
    write_sources(source, data)
    verify_sources(source, expected)
    ancestor_guard(source)
    receipt(EVIDENCE / (name + "-sources.json"), {"projection": m["arms"][name], "files": expected})
    setup_dirs(home, cache)
    env = env_for(home, sdk, cache)
    dotnet = sdk / "dotnet"
    project = source / MICRO / "Py.Micro.csproj"
    for p in (source / CORE / "obj", source / CORE / "bin", source / MICRO / "obj", source / MICRO / "bin"):
        need(not p.exists(), "before-build-carrier")
    restore = run_command(name + "-restore", [dotnet, "restore", project, "--configfile", config, "--source", feed,
                                               "--disable-parallel", "-m:1", "-nr:false"],
                          source, env, repo, temp)
    warning_free(regular(EVIDENCE / (name + "-restore.stdout")))
    warning_free(regular(EVIDENCE / (name + "-restore.stderr")))
    graph = graphs(source, cache, feed, config, sdk, m)
    cache_proof = verify_cache(cache, feed, m)
    verify_sources(source, expected, built=True)
    for p in (source / CORE / "bin", source / MICRO / "bin"):
        need(not p.exists(), "restore-created-binary")
    receipt(EVIDENCE / (name + "-graph.json"), {"graphs": graph, "cache": cache_proof})
    build = run_command(name + "-build", [dotnet, "build", project, "-c", "Release", "--no-restore", "-m:1",
                                           "-nr:false", "-p:UseSharedCompilation=false", "-warnaserror", "-v:normal"],
                        source, env, repo, temp)
    log = regular(EVIDENCE / (name + "-build.stdout"))
    warning_free(log, summary=True)
    warning_free(regular(EVIDENCE / (name + "-build.stderr")))
    compile_proof = csc_evidence(log, source, sdk, expected)
    bins = carriers(source, m)
    need(graphs(source, cache, feed, config, sdk, m) == graph and verify_cache(cache, feed, m) == cache_proof,
         "build-graph-custody")
    verify_sources(source, expected, built=True)
    receipt(EVIDENCE / (name + "-image.json"), {"compilers": compile_proof, "carriers": bins})
    micro = source / MICRO / "bin/Release/net10.0"
    trace = EVIDENCE / (name + ".hosttrace")
    need(not trace.exists(), "stale-hosttrace")
    execution = run_command(name + "-execute", [dotnet, "exec", "--runtimeconfig", micro / "Py.Micro.runtimeconfig.json",
                                                  "--depsfile", micro / "Py.Micro.deps.json", micro / "Py.Micro.dll"],
                            micro, env_for(home, sdk, cache, trace), repo, temp)
    need(regular(EVIDENCE / (name + "-execute.stderr")) == b"", "diagnostic-stderr")
    load = loaded(trace, source, sdk)
    rows = judged(regular(EVIDENCE / (name + "-execute.stdout")), name == "observed", m)
    check = {"projection": m["arms"][name], "commands": {name + "-restore": restore, name + "-build": build,
                                                          name + "-execute": execution},
             "graphs": graph, "cache": cache_proof, "compilers": compile_proof, "carriers": bins,
             "loaded": load, "rows": rows}
    receipt(EVIDENCE / (name + "-verified.json"), check)
    return check, expected, source, cache


def prove_arm(name, record, m, sdk, feed, config):
    proof, expected, source, cache = record
    need(parse(regular(EVIDENCE / (name + "-verified.json"))) == proof, "arm-receipt-custody")
    need(parse(regular(EVIDENCE / (name + "-sources.json"))) == {"projection": m["arms"][name], "files": expected}
         and parse(regular(EVIDENCE / (name + "-graph.json"))) == {"graphs": proof["graphs"], "cache": proof["cache"]}
         and parse(regular(EVIDENCE / (name + "-image.json"))) == {"compilers": proof["compilers"], "carriers": proof["carriers"]},
         "arm-intermediate-custody")
    for tag, command in proof["commands"].items():
        prove_command(tag, command)
    verify_sources(source, expected, built=True)
    need(graphs(source, cache, feed, config, sdk, m) == proof["graphs"]
         and verify_cache(cache, feed, m) == proof["cache"] and carriers(source, m) == proof["carriers"]
         and loaded(EVIDENCE / (name + ".hosttrace"), source, sdk) == proof["loaded"]
         and judged(regular(EVIDENCE / (name + "-execute.stdout")), name == "observed", m) == proof["rows"],
         "arm-final-recheck")
    log = regular(EVIDENCE / (name + "-build.stdout"))
    need(csc_evidence(log, source, sdk, expected) == proof["compilers"], "arm-final-compiler")
    return proof



def stream_hash(f, constructor):
    d = constructor()
    for block in iter(lambda: f.read(1024 * 1024), b""):
        d.update(block)
    return d.hexdigest()


def sdk_inventory(archive, sdk, expected_sha):
    with archive.open("rb") as f:
        need(stream_hash(f, hashlib.sha512) == expected_sha, "sdk-archive-custody")
    files = {}
    dirs = set()
    with tarfile.open(archive, "r|gz") as t:
        for member in t:
            name = member.name
            if name in (".", "./"):
                need(member.isdir(), "sdk-archive-root")
                continue
            if name.startswith("./"):
                name = name[2:]
            name = name.rstrip("/")
            normalized_path(name)
            p = sdk / name
            need(p.resolve() == p and not p.is_symlink(), "sdk-archive-path")
            if member.isdir():
                need(p.is_dir() and name not in files, "sdk-archive-directory")
                dirs.add(name)
                continue
            need(member.isfile() and name not in files and name not in dirs and p.is_file()
                 and p.stat().st_nlink == 1 and p.stat().st_size == member.size,
                 "sdk-archive-member")
            packed = t.extractfile(member)
            need(packed is not None, "sdk-archive-stream")
            with packed:
                digest = stream_hash(packed, hashlib.sha256)
            with p.open("rb") as actual:
                need(stream_hash(actual, hashlib.sha256) == digest, "sdk-extracted-byte-custody")
            mode = stat.S_IMODE(p.stat().st_mode)
            need(mode == (member.mode & 0o777), "sdk-extracted-mode")
            files[name] = [member.size, digest, mode]
    actual = set()
    for path in sdk.rglob("*"):
        need(not path.is_symlink() and path.resolve() == path and (path.is_dir() or path.is_file()),
             "sdk-inventory-path")
        if path.is_file():
            actual.add(path.relative_to(sdk).as_posix())
    need(actual == set(files) and len(files) > 4000, "sdk-extracted-census")
    return {"archiveSHA512": expected_sha, "files": len(files),
            "bytes": sum(x[0] for x in files.values()), "inventorySHA256": sha(canon(files))}


def main():
    global WORK, EVIDENCE, OWNER, OWNER_SHA, BASE_ENV, AFFINITY, DEVICES
    need(len(sys.argv) == 2, "arguments")
    need(os.environ.get("GITHUB_ACTIONS") == "true" and os.environ.get("GITHUB_EVENT_NAME") == "push"
         and os.environ.get("GITHUB_REPOSITORY", "").lower() == REPO.lower()
         and os.environ.get("GITHUB_REF") == "refs/heads/" + BRANCH
         and os.environ.get("GITHUB_RUN_ATTEMPT") == "1" and os.environ.get("PY172_XZ_APPROVED") == "1"
         and os.environ.get("RUNNER_OS") == "Linux" and os.environ.get("RUNNER_ARCH") == "X64"
         and sys.platform == "linux" and os.uname().machine == "x86_64", "first-push-environment")
    repo = Path(sys.argv[1]).resolve()
    temp = Path(os.environ["RUNNER_TEMP"]).resolve()
    need(repo == Path(os.environ["GITHUB_WORKSPACE"]).resolve() and repo.is_dir() and temp.is_dir()
         and not temp.is_relative_to(repo), "host-root")
    event = parse(Path(os.environ["GITHUB_EVENT_PATH"]).read_bytes())
    need(event.get("created") is True and event.get("deleted") is False and event.get("forced") is False
         and event.get("before") == "0" * 40 and event.get("after") == os.environ["GITHUB_SHA"]
         and event.get("ref") == os.environ["GITHUB_REF"], "first-push-event")
    safe_profile()
    os.umask(0o022)
    work_path = temp / "py172-xz-census-e526-work"
    result_path = temp / "py172-xz-census-e526-results"
    need(not work_path.exists() and not result_path.exists() and not work_path.is_symlink() and not result_path.is_symlink(),
         "fresh-host-root")
    AFFINITY = tuple(sorted(os.sched_getaffinity(0)))
    DEVICES = (repo.stat().st_dev, temp.stat().st_dev)
    resources(repo, temp, launch=True)
    work_path.mkdir()
    WORK = work_path
    result_path.mkdir()
    need(result_path.resolve() == result_path and not result_path.is_symlink(), "fresh-result-root")
    st = result_path.stat()
    owner = {"sha": os.environ["GITHUB_SHA"], "run": os.environ["GITHUB_RUN_ID"], "attempt": "1",
             "controllerSHA256": sha(regular(repo / HELP / "compare.py")), "directory": [st.st_dev, st.st_ino]}
    need(re.fullmatch(r"[0-9]+", owner["run"]) is not None, "owner-run")
    raw_owner = canon(owner) + b"\n"
    save(result_path / "owner.json", raw_owner)
    need(regular(result_path / "owner.json") == raw_owner, "owner-readback")
    OWNER = owner
    OWNER_SHA = sha(raw_owner)
    EVIDENCE = result_path
    evidence_owner()
    home = WORK / "home"
    home.mkdir()
    BASE_ENV = env_for(home)
    need(signal.getsignal(signal.SIGCHLD) == signal.SIG_DFL, "signal-admission")
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    helper = repo / HELP
    mraw = regular(helper / "manifest.json")
    need(sha(mraw) == MANIFEST_SHA, "manifest-identity")
    m = parse(mraw)
    need(m["refs"]["main"] == {"commit": PARENT, "tree": PARENT_TREE}, "manifest-parent")
    need(git_read(repo, "rev-parse", "HEAD").decode().strip() == os.environ["GITHUB_SHA"]
         and git_read(repo, "rev-list", "--parents", "-n", "1", "HEAD").decode().split() == [os.environ["GITHUB_SHA"], PARENT]
         and git_read(repo, "rev-parse", "HEAD^1^{tree}").decode().strip() == PARENT_TREE
         and not git_read(repo, "status", "--porcelain", "--untracked-files=all"), "helper-parent")
    changes = git_read(repo, "diff-tree", "--no-commit-id", "--name-status", "-r", "HEAD").decode().splitlines()
    addition = {".github/workflows/172-xz-census-e526-09acc.yml", HELP + "/compare.py", HELP + "/manifest.json"}
    addition.update(HELP + "/" + name for name in PAYLOADS)
    need(len(changes) == len(addition) and set(changes) == {"A\t" + p for p in addition}, "helper-only-leaves")
    payload = exact_payload(m, helper)
    receipt(EVIDENCE / "admission.json", {"refs": m["refs"], "helperTree": git_read(repo, "rev-parse", "HEAD^{tree}").decode().strip(),
                                        "manifestSHA256": MANIFEST_SHA, "parserControls": parser_controls(m),
                                        "profile": "fresh-linux-x64-no-runtime-overrides", "scope": "untimed-selected-classic"})
    fetch = run_command("immutable-refs", ["/usr/bin/git", "-C", repo, "fetch", "--no-tags", "--depth=1",
                                            "--no-recurse-submodules", "https://github.com/IAFahim/py.git",
                                            m["refs"]["base"]["commit"], m["refs"]["head"]["commit"]],
                        repo, BASE_ENV, repo, temp)
    stock = joined_core(repo, m)
    arms = {"stock": arm_blobs(stock, payload, False), "observed": arm_blobs(stock, payload, True)}
    for name, data in arms.items():
        need(blob_tree(inventory(data)) == m["arms"][name], "projection-tree")
    sdk = WORK / "sdk"
    sdk.mkdir()
    sdk_archive = WORK / "sdk.tgz"
    ref = m["refPack"]
    feed = WORK / "feed"
    feed.mkdir()
    archive = feed / ref["name"]
    curl = ["/usr/bin/curl", "--fail", "--silent", "--show-error", "--location", "--proto", "=https",
            "--proto-redir", "=https", "--max-time", "300", "--output"]
    install_download = run_command("sdk-download", curl + [sdk_archive, m["sdk"]["archiveURL"]], WORK, BASE_ENV, repo, temp)
    hasher = hashlib.sha512()
    with sdk_archive.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            hasher.update(chunk)
    need(hasher.hexdigest() == m["sdk"]["sha512"], "sdk-archive-sha512")
    extract = run_command("sdk-extract", ["/usr/bin/tar", "--no-same-owner", "-xzf", sdk_archive, "-C", sdk],
                          WORK, BASE_ENV, repo, temp)
    stage("sdk-source-custody")
    sdk_proof = sdk_inventory(sdk_archive, sdk, m["sdk"]["sha512"])
    receipt(EVIDENCE / "sdk-custody.json", sdk_proof)
    resources(repo, temp)
    pack_download = run_command("ref-pack-download", curl + [archive, ref["url"]], WORK, BASE_ENV, repo, temp)
    need(len(regular(archive)) == ref["bytes"] and sha(regular(archive)) == ref["sha256"], "ref-pack-sha256")
    sdkhome = WORK / "sdk-home"
    sdkcache = WORK / "sdk-version-cache"
    setup_dirs(sdkhome, sdkcache)
    sdk_env = env_for(sdkhome, sdk, sdkcache)
    v = run_command("sdk-version", [sdk / "dotnet", "--version"], WORK, sdk_env, repo, temp, 30)
    runtimes = run_command("sdk-runtimes", [sdk / "dotnet", "--list-runtimes"], WORK, sdk_env, repo, temp, 30)
    need(regular(EVIDENCE / "sdk-version.stdout").decode().strip() == m["sdk"]["version"], "sdk-version")
    runtime_lines = regular(EVIDENCE / "sdk-runtimes.stdout").decode().splitlines()
    netcore = [x for x in runtime_lines if x.startswith("Microsoft.NETCore.App ")]
    need(netcore == ["Microsoft.NETCore.App 10.0.14 [" + str(sdk / "shared/Microsoft.NETCore.App") + "]"],
         "sdk-runtime")
    receipt(EVIDENCE / "dependencies.json", {"sdkArchiveSHA512": hasher.hexdigest(), "refArchiveSHA256": ref["sha256"],
                                            "version": m["sdk"]["version"], "runtime": m["sdk"]["runtime"]})
    config = WORK / "NuGet.Config"
    need(not any(c in str(feed) for c in '<>&"'), "feed-path-xml")
    save(config, ('<configuration><packageSources><clear/><add key="local" value="' + str(feed)
                  + '"/></packageSources><auditSources><clear/></auditSources><fallbackPackageFolders><clear/>'
                  + '</fallbackPackageFolders></configuration>').encode())
    stock_record = arm("stock", arms["stock"], m, sdk, feed, config, repo, temp)
    observed_record = arm("observed", arms["observed"], m, sdk, feed, config, repo, temp)
    stage("final-custody")
    need(sdk_inventory(sdk_archive, sdk, m["sdk"]["sha512"]) == sdk_proof
         and parse(regular(EVIDENCE / "sdk-custody.json")) == sdk_proof, "sdk-final-custody")
    resources(repo, temp)
    stock_proof = prove_arm("stock", stock_record, m, sdk, feed, config)
    obs_proof = prove_arm("observed", observed_record, m, sdk, feed, config)
    stock_hash = stock_proof["carriers"][MICRO + "/bin/Release/net10.0/Py.dll"][2]
    obs_hash = obs_proof["carriers"][MICRO + "/bin/Release/net10.0/Py.dll"][2]
    need(stock_hash != obs_hash, "identical-product-carrier")
    need([r["fingerprint"] for r in stock_proof["rows"]] == [r["fingerprint"] for r in obs_proof["rows"]],
         "pair-fingerprint-drift")
    for n, p in (("immutable-refs", fetch), ("sdk-download", install_download), ("sdk-extract", extract),
                 ("ref-pack-download", pack_download), ("sdk-version", v), ("sdk-runtimes", runtimes)):
        prove_command(n, p)
    need(not PENDING and not git_read(repo, "status", "--porcelain", "--untracked-files=all"), "final-helper-custody")
    resources(repo, temp)
    summary = {"status": "MATCHED_UNTIMED_CENSUS", "stockRows": 6, "observedRows": 6, "raysPerRow": 1024,
               "stockTree": m["arms"]["stock"]["tree"], "observedTree": m["arms"]["observed"]["tree"],
               "stockProductSHA256": stock_hash, "observedProductSHA256": obs_hash,
               "stockRawSHA256": stock_proof["commands"]["stock-execute"]["stdoutSHA256"],
               "observedRawSHA256": obs_proof["commands"]["observed-execute"]["stdoutSHA256"],
               "rows": obs_proof["rows"], "scope": "selected-classic-net10-sse2-untimed"}
    receipt(EVIDENCE / "summary.json", summary)
    stage("complete")



def artifact_files():
    expected = {"owner.json", "admission.json", "dependencies.json", "sdk-custody.json", "summary.json", "terminal.json"}
    for stage_name in ("immutable-refs", "sdk-download", "sdk-extract", "ref-pack-download", "sdk-version", "sdk-runtimes",
                       "stock-restore", "stock-build", "stock-execute", "observed-restore", "observed-build", "observed-execute"):
        for suffix in (".stdout", ".stderr", ".command.json", ".result.json"):
            expected.add(stage_name + suffix)
    for name in ("stock", "observed"):
        for suffix in ("-sources.json", "-graph.json", "-image.json", "-verified.json", ".hosttrace"):
            expected.add(name + suffix)
    return expected


def seal_artifact():
    evidence_owner()
    allowed = artifact_files()
    files = {}
    for path in sorted(EVIDENCE.iterdir()):
        need(path.name in allowed and not path.is_symlink() and path.is_file() and path.stat().st_nlink == 1,
             "artifact-whitelist")
        data = regular(path)
        files[path.name] = [len(data), sha(data)]
    need({"owner.json", "terminal.json"} <= set(files) and files["owner.json"][1] == OWNER_SHA,
         "artifact-owner-custody")
    seal = {"owner": OWNER, "files": files}
    receipt(EVIDENCE / "artifact-seal.json", seal)
    evidence_owner()
    need(parse(regular(EVIDENCE / "artifact-seal.json")) == seal, "artifact-seal-readback")
    need({p.name for p in EVIDENCE.iterdir()} == set(files) | {"artifact-seal.json"}, "artifact-final-closure")
    for name, identity in files.items():
        raw = regular(EVIDENCE / name)
        need([len(raw), sha(raw)] == identity, "artifact-final-content")
    digest = sha(regular(EVIDENCE / "artifact-seal.json"))
    output = Path(os.environ["GITHUB_OUTPUT"])
    need(output.is_absolute() and output.resolve() == output and output.is_file() and not output.is_symlink(),
         "github-output-path")
    with output.open("a", encoding="ascii") as f:
        f.write("seal=" + digest + "\n")
        f.flush()
        os.fsync(f.fileno())


if __name__ == "__main__":
    code = 1
    reason = "unclassified-hold"
    try:
        main()
        code = 0
        reason = "complete"
    except Hold as e:
        reason = str(e)
        if re.fullmatch(r"[a-z0-9-]+", reason) is None:
            reason = "guard-hold"
    except BaseException:
        reason = "unexpected-error"
    finally:
        report = None
        if code == 0:
            try:
                report = parse(regular(EVIDENCE / "summary.json"))
                need(report["status"] == "MATCHED_UNTIMED_CENSUS", "summary-readback")
            except BaseException:
                code = 1
                reason = "summary-readback"
        terminal = {"status": "COMPLETE" if code == 0 else "HOLD", "stage": PHASE, "reason": reason}
        if EVIDENCE is not None and OWNER is not None:
            try:
                evidence_owner()
                receipt(EVIDENCE / "terminal.json", terminal)
                seal_artifact()
            except BaseException:
                code = 1
                terminal = {"status": "HOLD", "stage": PHASE, "reason": "artifact-seal-hold"}
        else:
            code = 1
        if code == 0:
            print(json.dumps(report, sort_keys=True, separators=(",", ":")), flush=True)
        print(json.dumps(terminal, sort_keys=True, separators=(",", ":")), flush=True)
    raise SystemExit(code)
