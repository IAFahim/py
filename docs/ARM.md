# ARM64 check

py gives the same bits on ARM64 as on x86. This page is the run that proves it, on an Apple Silicon Mac, an ARM64 Linux box or an Android phone, about 20 minutes.

## Result, 18 Dec 2026

Commit `3416ac4` (main `0bdf16a`, with the opt-in character rest mode) for the goldens and tests, `3fa06a2` for step 5, on a phone: OnePlus/OPPO CPH2819, Snapdragon 680 (4 Cortex-A73 at 2.8 GHz and 4 Cortex-A53 at 1.9 GHz), Android 17, .NET 10.0.16 `linux-musl-arm64` run as in [On an Android phone](#on-an-android-phone). The IL was built on Windows x64 and compiled by the phone's JIT.

| Check | Result |
|---|---|
| Goldens at 1, 4 and 8 workers | `GOLDEN-MATCH` |
| Goldens with `DOTNET_EnableHWIntrinsic=0`, 4 workers | `SCALAR-MATCH` |
| Py.Tests, Py.Character.Tests, Py.Vehicles.Tests, Py.Unity.Tests | 187, 115, 91 and 31 passed, 0 failed, 0 skipped (the same counts as x86) |
| Py.Tests on the netstandard2.1 build | 185 passed, 0 failed, 0 skipped |
| Unity 7 IL2CPP app (`78e43ce`), goldens at 1 and 4 workers | match, see [UNITY.md](UNITY.md) |

Rerun on 20 Dec 2026 at `a1ba437`, after `0866c75` changed the `pile`, `pile-persist` and `soak` goldens, on the same phone. All seven goldens match:

| Check | Result |
|---|---|
| .NET 10.0.16, goldens at 1, 4 and 8 workers | `GOLDEN-MATCH` |
| .NET 10.0.16 with `DOTNET_EnableHWIntrinsic=0`, 4 workers | `SCALAR-MATCH` |
| Unity 7000.0.0a23 IL2CPP app, `World.Step` at 1, 4 and 8 workers | match |
| The same app, `PyJobs.ScheduleStep` at 1, 4 and 8 workers | match |

Step 5 on the four A73 cores (BenchmarkDotNet short job, in process):

| Kernel | SIMD | Scalar or lane by lane | Gain |
|---|---|---|---|
| `SolveBlocks` against `SolveLanes`, 1,024 lanes | 230.7 us | 563.5 us | 2.4x |
| `SolveBlocks` against `SolveLanes`, 8,192 lanes | 2,946 us | 5,849 us | 2.0x |
| `WarmStartBlocks` against `WarmStartLanes`, 1,024 lanes | 107.8 us | 175.8 us | 1.6x |
| `WarmStartBlocks` against `WarmStartLanes`, 8,192 lanes | 1,818 us | 2,195 us | 1.2x |
| `BlocksNeonPerByte` against `BlocksScalarPerByte` | 0.174 ns | 0.244 ns | 1.4x |
| `AllBodiesVector` against `AllBodiesScalar`, 4,096 bodies | 152.5 us | 159.7 us | none (within the error) |

| Other | Time |
|---|---|
| `TreeBuildBench.Build`, 4,096 and 65,536 boxes | 1.97 ms, 40.7 ms |
| `RayMask`, `OverlapMask`, `GapMask`, 4,096 bodies | 79.6 ns, 24.6 ns, 71.6 ns |
| `VehicleSimulation.Step` per vehicle, 2 and 12 sub-steps | 3.02 us, 8.52 us (0 bytes) |

The short kernels show `-` under Allocated. Kernels that take longer than about 0.1 ms show 1 to 281 B, which grows with the time per call and not with the work: in process, BenchmarkDotNet counts the allocations of the whole process. The allocation tests in step 3 count the calling thread and pass with 0 B.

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

Note the commit you test.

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

What each covers: `HashBench.BlocksNeonPerByte` against `BlocksScalarPerByte` (the x86 rows `Blocks128`, `Blocks256`, `Blocks512` do nothing on ARM and can be ignored); `StepStageBench.WarmStartBlocks` and `SolveBlocks` (the `Vector128` contact solver, `AdvSimd.Arm64.Zip` transposes) against `WarmStartLanes` and `SolveLanes` (the same work lane by lane); `WideBench` (4-wide BVH ray, overlap and gap masks); `TreeBuildBench` (binning with `ConditionalSelect` min and max); `ForceBench` (force and torque columns with `Vector128`); the vehicle methods (four wheels on `Vector128` lanes). 

BenchmarkDotNet's disassembler crashes the process with a segmentation fault on `linux-musl-arm64` in process (any benchmark run with `--disasm` does it, also one that calls no py solver code). `ForceBench` asks for it with `[DisassemblyDiagnoser]`, so on Android build `Py.Micro` from a copy with those attributes removed.

## What a pass looks like

- `dotnet --info` says arm64.
- Step 3: every test project ends with `Failed: 0`. ARM may skip nothing: the counts must match an x86 run of the same commit (two tests are compiled out of Py.Tests on the netstandard2.1 build).
- Step 4: `GOLDEN-MATCH` and `SCALAR-MATCH` print and `diff` prints nothing (and `AOT-MATCH` if you ran it). One differing line means ARM gives different bits: keep the output folders and send the first differing tick of each file.
- Step 5: `BlocksNeonPerByte` is faster than `BlocksScalarPerByte`, and `SolveBlocks` and `WarmStartBlocks` are faster than `SolveLanes` and `WarmStartLanes`. Add the numbers with the machine (chip, cores, OS) to the result table above.

## On an Android phone

No root and no app is needed, only USB debugging. Android cannot load glibc or musl programs by itself, so the musl build of .NET gets its own loader and libraries in `/data/local/tmp`.

1. Build on the PC: `dotnet build py.slnx -c Release`, then `dotnet build tools/Py.Golden -c Release`. Pack the tree without `.git` and `obj`. Build `tests/Py.Tests` again with `-p:PyNetStandard=true` and pack its `bin` separately, because it writes to the same folder.
2. Download the .NET 10 SDK for `linux-musl-arm64` and, from Alpine's `aarch64` main repository, `musl`, `libstdc++`, `libgcc`, `libssl3` and `libcrypto3`.
3. Push musl's `ld-musl-aarch64.so.1` as `/data/local/tmp/needlepy` and the libraries into one `lib` folder (`libstdc++.so.6`, `libgcc_s.so.1`, `libssl.so.3`, `libcrypto.so.3`), and unpack the SDK next to them.
4. In the SDK's `dotnet` file, replace the bytes `/lib/ld-musl-aarch64.so.1` with the loader's path, padded with zero bytes. The path must be at most 25 characters, and `/data/local/tmp/needlepy` is 24.
5. In `adb shell` set `LD_LIBRARY_PATH` to the `lib` folder, `DOTNET_SYSTEM_GLOBALIZATION_INVARIANT=1`, and `HOME`, `TMPDIR` and `DOTNET_CLI_HOME` to folders under `/data/local/tmp`. `dotnet --info` then says `Architecture: arm64`.
6. Run step 4 as written. For step 3 use `dotnet vstest <Tests>.dll` in each `bin/Release/net10.0` folder, one project at a time (the phone has little free memory). For step 5 run `taskset f0 dotnet Py.Micro.dll --job short --inProcess --filter ...` on the big cores.
