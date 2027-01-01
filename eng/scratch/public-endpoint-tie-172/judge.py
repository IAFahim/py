"""Read-only exact one-Fact Py pair judge. Never launches builds or tests."""
import argparse
import base64
import hashlib
import json
import re
import shlex
import sys
import uuid
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

MANIFEST_SHA = "cbcdbaa3d5f15a76050fc52fd8e92a0d0ba4272b95af0d7e6963cd67a49aed55"
CORE = Path("src/Py")
TEST = Path("tests/Py.Tests")
FIXTURE = TEST / "LayeredRetainedEndpointTieTests.cs"
TFM = Path("Release/net10.0")
NS = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"

def need(ok, code):
    if not ok:
        raise ValueError(code)

def physical(path, directory=False):
    p = Path(path)
    need(p.is_absolute() and p.resolve() == p and not p.is_symlink(), "nonphysical-path")
    need(p.is_dir() if directory else p.is_file() and p.stat().st_nlink == 1, "nonphysical-kind")
    return p if directory else p.read_bytes()

def sha(b):
    return hashlib.sha256(b).hexdigest()

def git(b):
    return hashlib.sha1(b"blob " + str(len(b)).encode() + b"\0" + b).hexdigest()

def canon(x):
    return json.dumps(x, sort_keys=True, separators=(",", ":")).encode()

def obj(path):
    def unique(pairs):
        out = {}
        for k, v in pairs:
            need(k not in out, "duplicate-json-key")
            out[k] = v
        return out
    return json.loads(physical(path), object_pairs_hook=unique)

def pin(path, expected):
    raw = physical(path)
    need([len(raw), sha(raw)] == expected, "byte-identity")
    return raw

def check_source(source, rows):
    files = {}
    for p in source.rglob("*"):
        need(not p.is_symlink() and p.resolve() == p, "source-link")
        relative = p.relative_to(source)
        if any(relative.is_relative_to(project / gen) for project in (CORE, TEST) for gen in ("obj", "bin")):
            continue
        if p.is_file():
            files[relative.as_posix()] = p
        else:
            need(p.is_dir(), "source-kind")
    need(set(files) == {x[0] for x in rows}, "source-census")
    for n, size, blob, digest in rows:
        data = pin(files[n], [size, digest])
        need(git(data) == blob, "source-git")

def check_packages(cache, feed, expected):
    need({p.name for p in feed.iterdir()} == {k.replace("/", ".") + ".nupkg" for k in expected}, "feed-census")
    need({p.name for p in cache.iterdir()} == {k.split("/")[0] for k in expected}, "cache-census")
    for name, contract in expected.items():
        ident, version = name.split("/")
        pkg = physical(cache / ident / version, True)
        need({p.name for p in pkg.parent.iterdir()} == {version}, "package-version")
        archive_name = name.replace("/", ".") + ".nupkg"
        data = pin(feed / archive_name, [contract["bytes"], contract["sha256"]])
        need(base64.b64encode(hashlib.sha512(data).digest()).decode() == contract["rawSHA512Base64"], "archive-sha512")
        need(physical(pkg / archive_name) == data, "archive-copy")
        need(physical(pkg / (archive_name + ".sha512")).decode() == contract["nugetSHA512File"], "archive-cache-sha512")
        need(obj(pkg / ".nupkg.metadata") == {"version": 2, "contentHash": contract["normalizedContentHash"], "source": str(feed)}, "package-metadata")
        members = set()
        with zipfile.ZipFile(feed / archive_name) as z:
            listed = set(z.namelist())
            need(set(contract["excludedArchivePaths"]) <= listed, "archive-exclusion")
            for info in z.infolist():
                n = info.filename
                if info.is_dir() or n in contract["excludedArchivePaths"]:
                    continue
                local = contract["aliases"].get(n, n)
                relative = Path(local)
                need(not relative.is_absolute() and ".." not in relative.parts and local not in members, "archive-member-shape")
                need(physical(pkg / relative) == z.read(info), "archive-extract")
                members.add(local)
        need(len(members) == contract["memberCount"], "archive-member-count")
        paths = set()
        for p in pkg.rglob("*"):
            need(not p.is_symlink() and p.resolve() == p, "cache-link")
            if p.is_file():
                paths.add(p.relative_to(pkg).as_posix())
            else:
                need(p.is_dir(), "cache-kind")
        need(paths == members | {archive_name, archive_name + ".sha512", ".nupkg.metadata"} and len(paths) == contract["cacheFiles"], "package-extraction-census")

def normalize(x, mapping, *, assert_sha512=None, field=()):
    if assert_sha512 is not None and field == ("libraries", "xunit.assert/2.9.3", "sha512"):
        need(isinstance(x, str) and x == assert_sha512, "assert-package-graph-sha512")
        return x
    if isinstance(x, str):
        for a, b in mapping.items():
            if x == a or x.startswith(a + "/"):
                return b + x[len(a):]
        need(not x.startswith("/"), "unknown-graph-path")
        return x
    if isinstance(x, list):
        return [normalize(a, mapping, assert_sha512=assert_sha512, field=field+(i,)) for i, a in enumerate(x)]
    if isinstance(x, dict):
        out = {}
        for k, v in x.items():
            n = normalize(k, mapping)
            need(n not in out, "duplicate-normalized-graph")
            out[n] = normalize(v, mapping, assert_sha512=assert_sha512, field=field+(k,))
        return out
    return x

def check_graph(source, cache, feed, config, sdk, m):
    mapping = {str(source): "<src>", str(cache): "<cache>", str(feed): "<feed>", str(config): "<config>", str(sdk): "<sdk>"}
    core = obj(source / CORE / "obj/project.assets.json")
    test = obj(source / TEST / "obj/project.assets.json")
    for v in (core, test):
        restore = v["project"]["restore"]
        need(v["packageFolders"] == {str(cache): {}} and restore["sources"] == {str(feed): {}} and restore["configFilePaths"] == [str(config)], "graph-source")
        need(not v.get("logs"), "restore-warning")
    need(sha(canon(normalize(core, mapping))) == m["coreGraphCanonicalSHA256"], "core-graph")
    t = m["testTargets"]
    expected = dict(t["packages"], **{"Py.Physics/0.1.0-alpha.1": t["core"]})
    need(test["targets"] == {"net10.0": expected} and set(test["libraries"]) == set(expected), "test-target-graph")
    for k, v in test["libraries"].items():
        if k != "Py.Physics/0.1.0-alpha.1":
            need(v["type"] == "package" and v["sha512"] == m["packageArchives"][k.lower()]["normalizedContentHash"], "package-graph-identity")
        else:
            need(v["type"] == "project" and (source / TEST / v["path"]).resolve() == source / CORE / "Py.csproj", "core-project-identity")
    p = test["project"]
    need(p["restore"]["projectName"] == "Py.Tests" and p["restore"]["projectPath"] == str(source / TEST / "Py.Tests.csproj"), "test-project")
    f = p["restore"]["frameworks"]["net10.0"]["projectReferences"]
    need(set(f) == {str(source / CORE / "Py.csproj")} and p["frameworks"]["net10.0"]["dependencies"] == t["projectPackageReferences"], "focused-reference-graph")
    assert_sha512 = m["packageArchives"]["xunit.assert/2.9.3"]["normalizedContentHash"]
    decoded = base64.b64decode(assert_sha512, validate=True)
    need(len(decoded) == 64 and base64.b64encode(decoded).decode() == assert_sha512, "assert-package-sha512-encoding")
    return sha(canon(normalize(test, mapping, assert_sha512=assert_sha512)))

def compiler(log, source, sdk, cache, rows, m):
    csc = sdk / "sdk/10.0.403/Roslyn/bincore/csc"
    physical(csc)
    t = log.decode("utf-8", errors="strict")
    need(re.search(r"(?m)^\s*0 Warning\(s\)\s*$", t) and re.search(r"(?m)^\s*0 Error\(s\)\s*$", t), "build-warning-summary")
    need(not re.search(r"(?im)^.*?:\s+(?:warning|error)\s+[A-Z]+\d+", t), "build-diagnostic")
    commands = []
    for l in t.splitlines():
        l = re.sub(r"^\s*\d+>", "", l).strip()
        if l.startswith(str(csc) + " ") or l.startswith('"' + str(csc) + '" '):
            commands.append(shlex.split(l, posix=True))
    need(len(commands) == 2, "compiler-count")
    refs_sdk = {p.resolve() for p in (sdk / "packs/Microsoft.NETCore.App.Ref/10.0.14/ref/net10.0").glob("*.dll")}
    need(len(refs_sdk) == 167, "sdk-ref-count")
    package_refs = {}
    for k, v in m["testTargets"]["packages"].items():
        for a in v.get("compile", {}):
            if a.endswith(".dll"):
                p = cache / k.lower() / a
                package_refs.setdefault(p.name, set()).add(p)
    package_analyzers = {cache / "xunit.analyzers/1.18.0/analyzers/dotnet/cs" / n for n in ("xunit.analyzers.dll", "xunit.analyzers.fixes.dll")}
    found = {}
    pdb = str(source / FIXTURE)
    for cmd in commands:
        need(cmd[0] == str(csc), "compiler-path")
        args = cmd[1:]
        out = [a[5:] for a in args if a.startswith("/out:")]
        need(len(out) == 1, "compiler-output")
        name = Path(out[0]).name
        need(name in ("Py.dll", "Py.Tests.dll") and name not in found, "compiler-unique-output")
        project = CORE if name == "Py.dll" else TEST
        pr = source / project
        objdir = pr / "obj" / TFM
        need((pr / out[0]).resolve() == objdir / name, "compiler-output-path")
        source_paths = [(pr / a).resolve() for a in args if a.endswith(".cs") and not re.match(r"^/[A-Za-z][A-Za-z0-9_-]*:", a)]
        tracked = {source / r[0] for r in rows if Path(r[0]).is_relative_to(project) and r[0].endswith(".cs")}
        generated = {objdir / ".NETCoreApp,Version=v10.0.AssemblyAttributes.cs", objdir / (name[:-4] + ".AssemblyInfo.cs")}
        if project == TEST:
            program = m["projectedRuntime"]["sdkProgram"]
            p = cache / program["relative"]
            pin(p, [program["bytes"], program["sha256"]])
            generated |= {objdir / "Py.Tests.GlobalUsings.g.cs", p}
        need(len(source_paths) == len(set(source_paths)) and set(source_paths) == tracked | generated, "compiler-source-census")
        for p in source_paths:
            physical(p)
        refs = [(pr / a.split(":", 1)[1]).resolve() for a in args if a.startswith(("/reference:", "/r:"))]
        need(len(refs) == len(set(refs)), "duplicate-reference")
        wanted = set(refs_sdk)
        if project == TEST:
            wanted.add(source / CORE / "obj" / TFM / "ref/Py.dll")
            extra = set(refs) - wanted
            need(len(extra) == len(package_refs) and {p.name for p in extra} == set(package_refs)
                 and all(p in package_refs[p.name] for p in extra), "test-package-reference-census")
            wanted |= extra
        need(set(refs) == wanted, "compiler-reference-census")
        seen = set()
        for a in args:
            if a.startswith("/analyzer:"):
                p = (pr / a.split(":", 1)[1]).resolve()
                physical(p)
                need(p.is_relative_to(sdk) or project == TEST and p in package_analyzers, "foreign-analyzer")
                seen.add(p)
            if a.startswith("/embed:"):
                need((pr / a.split(":", 1)[1]).resolve() in tracked | generated, "foreign-embedded-source")
            need(not a.startswith("@") and not a.startswith("/additionalfile:"), "extra-compiler-input")
        need(project == CORE or package_analyzers <= seen, "missing-test-analyzer")
        need(all(x in args for x in ("/unsafe+", "/warnaserror+", "/optimize+")), "compiler-profile")
        if project == TEST:
            hits = []
            for a in args:
                if a.startswith("/pathmap:"):
                    for pair in a.partition(":")[2].split(","):
                        left, sep, right = pair.partition("=")
                        need(bool(sep), "pathmap-shape")
                        if pdb == left.rstrip("/") or pdb.startswith(left.rstrip("/") + "/"):
                            hits.append(right.rstrip("/") + pdb[len(left.rstrip("/")):])
            need(len(hits) <= 1, "ambiguous-pdb-map")
            if hits: pdb = hits[0]
        found[name] = {"argvSHA256": sha(canon(cmd)), "sourceFiles": len(source_paths), "references": len(refs), "generated": {p.name: sha(physical(p)) for p in sorted(generated)}}
    need(set(found) == {"Py.dll", "Py.Tests.dll"}, "compiler-census")
    return found, pdb

def image(source, m):
    core = source / CORE / "bin" / TFM
    test = source / TEST / "bin" / TFM
    need({p.name for p in core.iterdir()} == {"Py.dll", "Py.pdb", "Py.deps.json"}, "core-carriers")
    known = m["hostDLLs"]
    names = {"Py.dll", "Py.pdb", "Py.Tests.dll", "Py.Tests.pdb", "Py.Tests.deps.json", "Py.Tests.runtimeconfig.json", ".msCoverageSourceRootsMapping_Py.Tests"}
    files = {p.relative_to(test).as_posix() for p in test.rglob("*") if p.is_file()}
    need(files == set(known) | names, "test-carrier-census")
    for p in test.rglob("*"):
        need(not p.is_symlink() and p.resolve() == p, "carrier-link")
    for k, v in known.items():
        pin(test / k, [v["bytes"], v["sha256"]])
    for n in ("Py.dll", "Py.pdb"):
        need(physical(core / n) == physical(test / n), "copied-core")
    graph = m["projectedRuntime"]
    need(sha(canon(obj(test / "Py.Tests.deps.json"))) == graph["projectedDepsCanonicalSHA256"], "focused-deps-graph")
    need(sha(canon(obj(test / "Py.Tests.runtimeconfig.json"))) == graph["runtimeconfigCanonicalSHA256"], "runtimeconfig")
    return test, {n: sha(physical(test / n)) for n in sorted(names)}

def guard_receipt(evidence, stage, expected, argv, lim, active):
    r = obj(evidence / (stage + ".result.json"))
    p = evidence / (stage + ".command.json")
    need(sha(physical(p)) == r["commandSHA256"] and obj(p)["argv"] == list(map(str, argv)), "command-custody")
    for k in ("stdout", "stderr"):
        need(sha(physical(evidence / (stage + "." + k))) == r[k + "SHA256"], "raw-command-custody")
    need(r["exit"] == expected and r["terminalGroupEmpty"] is True and r["samples"] > 0, "phase-terminal")
    def floors(v, start=False):
        need(v["memKiB"] >= lim["launchMemKiB" if start else "activeMemKiB"] and v["workspaceFree"] > lim["workspaceFreeGreaterThan"] and v["scratchFree"] > lim["scratchFreeGreaterThan"], "phase-floor")
    floors(obj(p)["admission"], True); floors(r["launchAdmission"], True); floors(r["minimum"]); floors(r["post"])
    need(r["post"]["ownLive"] == 0 and r["launchAdmission"]["ownLive"] == 0, "phase-owns-process")
    if active:
        need(r["activeSamples"] > 0, "phase-active")
        floors(r["activeMinimum"])
    return r

def loader(trace, test, sdk, m):
    s = physical(trace).decode("utf-8", errors="strict")
    rt = sdk / "shared/Microsoft.NETCore.App/10.0.14"
    expected = "CoreCLR path = '" + str(rt / "libcoreclr.so") + "', CoreCLR dir = '" + str(rt) + "/'"
    count = m["expected"]["testHostInvocations"]
    need(s.count(expected) == count and s.count("--- Invoked hostpolicy [version: 10.0.14 @Commit:") == count, "vstest-runtime")
    entries = re.findall(r"(?m)^\s*Adding tpa entry:\s*(.+?), AssemblyVersion: [^\r\n]*?, FileVersion: [^\r\n]*$", s)
    for n in ("Py.dll", "Py.Tests.dll", "testhost.dll", "xunit.assert.dll", "xunit.core.dll", "xunit.execution.dotnet.dll"):
        need([p for p in entries if Path(p).name == n] == [str(test / n)], "vstest-loaded-carrier")
    for option, name in (("--runtimeconfig", "Py.Tests.runtimeconfig.json"), ("--depsfile", "Py.Tests.deps.json")):
        need(s.count("Parsed known arg " + option + " = " + str(test / name)) == 1, "vstest-loaded-dependency")
    return sha(physical(trace))

def children(e, tag):
    return e.findall(NS + tag)

def only(e, tag):
    a = children(e, tag)
    need(len(a) == 1, "trx-structure")
    return a[0]

def guid(s):
    return str(uuid.UUID(s))

def trx(p, test, pdb, role, m):
    raw = physical(p)
    need(len(raw) < 2 * 1024 * 1024 and b"<!DOCTYPE" not in raw.upper() and b"<!ENTITY" not in raw.upper(), "trx-unsafe")
    root = ET.fromstring(raw)
    need(root.tag == NS + "TestRun", "trx-root")
    c = m["expected"]; name = c["name"]; red = role == "base"
    need(len(root.findall(".//" + NS + "UnitTestResult")) == 1, "trx-result-census")
    r = only(only(root, "Results"), "UnitTestResult")
    d = only(only(root, "TestDefinitions"), "UnitTest")
    e = only(only(root, "TestEntries"), "TestEntry")
    need(all(len(list(only(root, key))) == 1 for key in ("Results", "TestDefinitions", "TestEntries")), "trx-direct-census")
    meth = only(d, "TestMethod")
    status = "Failed" if red else "Passed"
    need(r.get("testName") == d.get("name") == name and r.get("outcome") == status, "trx-exact-result")
    assembly = str(test / "Py.Tests.dll")
    need(meth.get("codeBase") == assembly and d.get("storage") == assembly.lower()
         and meth.get("className") + "." + meth.get("name") == name and meth.get("adapterTypeName") == c["adapter"], "trx-definition")
    tid = guid(r.get("testId")); eid = guid(r.get("executionId")); run = guid(root.get("id"))
    need(tid == guid(d.get("id")) == guid(e.get("testId")) and eid == guid(only(d, "Execution").get("id")) == guid(e.get("executionId"))
         and r.get("testListId") == e.get("testListId") and guid(r.get("relativeResultsDirectory")) == eid, "trx-joins")
    summary = only(root, "ResultSummary")
    need(summary.get("outcome") == ("Failed" if red else "Completed"), "trx-summary")
    counters = only(summary, "Counters").attrib
    zeros = {"error","timeout","aborted","inconclusive","passedButRunAborted","notRunnable","notExecuted","disconnected","warning","completed","inProgress","pending"}
    want = {k:"0" for k in zeros}
    want.update(total="1", executed="1", passed="0" if red else "1", failed="1" if red else "0")
    need(counters == want, "trx-counters")
    stdout = only(only(summary, "Output"), "StdOut").text or ""
    need(stdout.count(c["banner"]) == 1 and all(len(re.findall(x, stdout, re.M)) == 1 for x in (
        r"^\[xUnit.net [0-9:.]+\]   Discovering: Py.Tests$", r"^\[xUnit.net [0-9:.]+\]   Discovered:  Py.Tests$",
        r"^\[xUnit.net [0-9:.]+\]   Starting:    Py.Tests$", r"^\[xUnit.net [0-9:.]+\]   Finished:    Py.Tests$")), "trx-adapter-discovery")
    info = root.findall(".//" + NS + "ErrorInfo")
    if red:
        fail = only(only(r, "Output"), "ErrorInfo")
        need(info == [fail] and only(fail, "Message").text == c["marker"], "trx-exact-red-marker")
        stack = only(fail, "StackTrace").text or ""
        frames = re.findall(r"(?m)^\s*at " + re.escape(name) + r"\(\) in " + re.escape(pdb) + r":line (\d+)\s*$", stack)
        need(len(frames) == 1 and int(frames[0]) in c["expectedRedAssertionLines"], "trx-red-site")
        runinfos = summary.findall(NS + "RunInfos/" + NS + "RunInfo")
        need(len(runinfos) <= 1 and all(i.get("outcome") == "Error" and re.fullmatch(r"\[xUnit.net [0-9:.]+\]     " + re.escape(name) + r" \[FAIL\]", only(i, "Text").text or "") for i in runinfos), "trx-unexpected-run-error")
    else:
        need(not info and not summary.findall(NS + "RunInfos/" + NS + "RunInfo"), "trx-unexpected-error")
    return {"role":role,"outcome":status,"testId":tid,"executionId":eid,"runId":run,"trxSHA256":sha(raw),"redMarker":c["marker"] if red else None}

def role_pre(a, m, sdk, feed, evidence, label, role, source, cache):
    source, cache = (physical(x, True) for x in (source, cache))
    rows = m["coreRows"][role] + m["commonRows"]
    check_source(source, rows)
    check_packages(cache, feed, m["packageArchives"])
    graph = check_graph(source, cache, feed, a.config, sdk, m)
    compiler_proof, pdb = compiler(physical(evidence / (label+"-build.stdout")), source, sdk, cache, rows, m)
    test, carriers = image(source, m)
    dotnet=sdk/"dotnet";project=source/TEST/"Py.Tests.csproj"
    restore=[dotnet,"restore",project,"--configfile",a.config,"--source",feed,"--disable-parallel","-m:1","-nr:false"]
    build=[dotnet,"build",project,"-c","Release","--no-restore","-m:1","-nr:false","-p:UseSharedCompilation=false","-warnaserror","-v:normal"]
    receipts = {}
    for tag, argv in (("restore",restore),("build",build)):
        guard_receipt(evidence, label+"-"+tag, 0, argv, m["limits"], tag=="build")
        receipts[tag] = sha(physical(evidence / (label+"-"+tag+".result.json")))
    proof={"role":role,"graphSHA256":graph,"graphRawSHA256":{str(p):sha(physical(source/p/"obj/project.assets.json")) for p in (CORE,TEST)},
           "compiler":compiler_proof,"carrierSHA256":carriers,"pdbPathSHA256":sha(pdb.encode()),"commandResultSHA256":receipts,
           "sourceTree":m["projectedTrees"][role]["focused"]["tree"]}
    return test, pdb, proof

def main():
    p = argparse.ArgumentParser()
    for name in ("manifest","sdk","feed","config","evidence","settings","stock-source","head-source","stock-cache","head-cache","stock-results","head-results"):
        p.add_argument("--"+name, required=True, type=Path)
    choice=p.add_mutually_exclusive_group()
    choice.add_argument("--pre", choices=("stock","observed"))
    choice.add_argument("--only", choices=("stock","observed"))
    a = p.parse_args()
    m = obj(a.manifest)
    need(sha(physical(a.manifest)) == MANIFEST_SHA, "manifest-hash")
    sdk, feed, evidence = (physical(x, True) for x in (a.sdk,a.feed,a.evidence))
    need(physical(a.settings).decode().strip() == m["expected"]["serialSetting"], "runsettings")
    scope=[a.stock_source,a.stock_cache,a.stock_results,a.head_source,a.head_cache,a.head_results]
    need(all(x.is_absolute() and x.resolve()==x for x in scope) and len(set(scope))==6 and
         all(not x.is_relative_to(y) for x in scope for y in scope if x!=y), "distinct-arm-inputs")
    results = []
    for label, role, source, cache, resultdir in (("stock","base",a.stock_source,a.stock_cache,a.stock_results),("observed","head",a.head_source,a.head_cache,a.head_results)):
        if (a.pre is not None and a.pre != label) or (a.only is not None and a.only != label):
            continue
        test,pdb,pre=role_pre(a,m,sdk,feed,evidence,label,role,source,cache)
        if a.pre == label:
            print(json.dumps(pre,sort_keys=True))
            return
        need(obj(evidence / (label+"-pre.json")) == pre, "pre-execution-image-custody")
        resultdir=physical(resultdir,True)
        execute=[sdk/"dotnet","vstest",test/"Py.Tests.dll","--TestAdapterPath:"+str(test),"--Settings:"+str(a.settings),"--TestCaseFilter:FullyQualifiedName="+m["expected"]["name"],"--Logger:trx;LogFileName=actual.trx","--ResultsDirectory:"+str(resultdir)]
        guard_receipt(evidence,label+"-execute",1 if role=="base" else 0,execute,m["limits"],True)
        trace=loader(evidence/(label+".hosttrace"),test,sdk,m)
        need({x.name for x in resultdir.iterdir()} == {"actual.trx"}, "result-dir-census")
        report=trx(resultdir/"actual.trx",test,pdb,role,m)
        report.update(preExecutionSHA256=sha(physical(evidence/(label+"-pre.json"))),traceSHA256=trace,graphSHA256=pre["graphSHA256"],
                      sourceTree=pre["sourceTree"],carrierSHA256=pre["carrierSHA256"])
        results.append(report)
    if a.only is not None:
        need(len(results)==1,"single-role-census")
        print(json.dumps({"status":"MATCHED_ROLE_ONLY","rows":results},sort_keys=True))
        return
    x,y=results
    need(x["testId"]==y["testId"] and x["executionId"]!=y["executionId"] and x["runId"]!=y["runId"],"matched-test-identity")
    need(x["carrierSHA256"]["Py.dll"] != y["carrierSHA256"]["Py.dll"] and x["sourceTree"]!=y["sourceTree"], "distinct-product-arms")
    print(json.dumps({"status":"MATCHED_PUBLIC_ENDPOINT_STOCK_RED_HEAD_GREEN","rows":results},sort_keys=True))
if __name__ == "__main__":
    try:
        main()
    except Exception:
        print("HOLD focused matched endpoint evidence",file=sys.stderr)
        sys.exit(1)
