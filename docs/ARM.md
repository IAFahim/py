# ARM64 check

py has never run on ARM. Every SIMD kernel has an AdvSimd or `Vector128` path that tests compare bit for bit with the scalar path, but those tests have only run on x86. This page is the one run that proves them: an Apple Silicon Mac or an ARM64 Linux box, about 20 minutes.

## 1. Install .NET 10

The same script works on macOS and Linux:

```sh
curl -sSL https://dot.net/v1/dotnet-install.sh -o dotnet-install.sh
bash dotnet-install.sh --channel 10.0
export DOTNET_ROOT="$HOME/.dotnet"
export PATH="$DOTNET_ROOT:$PATH"
dotnet --info
```

`dotnet --info` must show `Architecture: arm64` and an `osx-arm64` or `linux-arm64` RID. If it shows x64, you are running under Rosetta or an x64 install: stop and fix that first.

On Linux, if the first `dotnet` command complains about ICU, install it (`sudo apt-get install -y libicu-dev` on Debian or Ubuntu).

## 2. Clone

```sh
git clone https://github.com/IAFahim/py
cd py
git rev-parse --short HEAD
```

The repository is private, so git needs your GitHub credentials (`gh auth login` first, or `gh repo clone IAFahim/py`). Note the commit you test.

## 3. Test gate

```sh
dotnet build py.slnx -c Release
dotnet test py.slnx -c Release --no-build
dotnet test tests/Py.Tests -c Release -p:PyNetStandard=true
```

These include the SIMD-against-scalar tests that matter on ARM: `SnapshotTests` (PyHash `BlocksNeon` against `BlocksScalar`), `SolverSimdTests` (contact blocks, `AdvSimd.Arm64.Zip` transposes), `WideTests` and `MinMaxTests` (BVH masks, branchless min and max), `BroadphaseTests` (tree builds), `GoldenTests` (all four golden scenarios in process at 1 and 4 workers), Py.Vehicles `LaneTests` and Py.Character `SimdTests`.

## 4. Goldens at 1 and 4 workers

```sh
dotnet build tools/Py.Golden -c Release
mkdir -p /tmp/py-w1 /tmp/py-w4 /tmp/py-scalar /tmp/py-aot-out
dotnet tools/Py.Golden/bin/Release/net10.0/Py.Golden.dll -w 1 -o /tmp/py-w1
dotnet tools/Py.Golden/bin/Release/net10.0/Py.Golden.dll -w 4 -o /tmp/py-w4
diff -r /tmp/py-w1 tests/Py.Tests/Golden && diff -r /tmp/py-w4 tests/Py.Tests/Golden && echo GOLDEN-MATCH
```

Then the same with every intrinsic off, which forces the scalar paths, so a mismatch can be pinned on NEON or on the JIT:

```sh
DOTNET_EnableHWIntrinsic=0 dotnet tools/Py.Golden/bin/Release/net10.0/Py.Golden.dll -w 4 -o /tmp/py-scalar
diff -r /tmp/py-scalar tests/Py.Tests/Golden && echo SCALAR-MATCH
```

Optional, NativeAOT (needs the platform's native toolchain: Xcode command line tools on a Mac, `clang` and `zlib1g-dev` on Linux):

```sh
RID=$(dotnet --info | awk '/ RID:/ {print $2; exit}')
dotnet publish tools/Py.Golden -c Release -r "$RID" -p:PyAot=true -o /tmp/py-aot
/tmp/py-aot/Py.Golden -w 4 -o /tmp/py-aot-out
diff -r /tmp/py-aot-out tests/Py.Tests/Golden && echo AOT-MATCH
```

## 5. Micro benchmarks of the AdvSimd paths

```sh
dotnet run -c Release --project benchmarks/Py.Micro -- --job short --filter '*HashBench*' '*StepStageBench.*Blocks' '*StepStageBench.*Lanes' '*WideBench*' '*TreeBuildBench*' '*ForceBench*'
dotnet run -c Release --project benchmarks/Py.Vehicles.Bench -- --methods VehicleSimulation
```

What each covers: `HashBench.BlocksNeonPerByte` against `BlocksScalarPerByte` (the x86 rows `Blocks128`, `Blocks256`, `Blocks512` do nothing on ARM and can be ignored); `StepStageBench.WarmStartBlocks` and `SolveBlocks` (the `Vector128` contact solver, `AdvSimd.Arm64.Zip` transposes) against `WarmStartLanes` and `SolveLanes` (the same work lane by lane); `WideBench` (4-wide BVH ray, overlap and gap masks); `TreeBuildBench` (binning with `ConditionalSelect` min and max); `ForceBench` (force and torque columns with `Vector128`); the vehicle methods (four wheels on `Vector128` lanes). If BenchmarkDotNet's disassembler fails on ARM, the timing tables still print; send the tables.

## What a pass looks like

- `dotnet --info` says arm64.
- Step 3: every test project ends with `Failed: 0`. On the commit this page was written for (x86, 18 Dec 2026): Py.Tests 139, Py.Character.Tests 99, Py.Vehicles.Tests 91, Py.Unity.Tests 29, and Py.Tests 137 on the netstandard2.1 build (two tests are compiled out there). ARM may skip nothing; the counts must match.
- Step 4: `GOLDEN-MATCH` and `SCALAR-MATCH` print and `diff` prints nothing (and `AOT-MATCH` if you ran it). One differing line means ARM gives different bits: keep the output folders and send the first differing tick of each file.
- Step 5: every row shows `-` or `0 B` under Allocated, `BlocksNeonPerByte` is several times faster than `BlocksScalarPerByte`, and `SolveBlocks` and `WarmStartBlocks` are faster than `SolveLanes` and `WarmStartLanes` (on x86: 0.93 ms against 3.2 ms, 0.27 ms against 0.75 ms). Send the tables with the machine (chip, cores, OS) so PLAN.md can record them next to the x86 numbers.
