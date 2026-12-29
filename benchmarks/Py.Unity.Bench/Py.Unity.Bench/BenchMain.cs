using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;
using Unity.Mathematics;
using UnityEngine;

namespace Py.Unity.Bench
{
    [UnityEngine.Scripting.Preserve]
    public static class BenchMain
    {
#if UNITY_EDITOR
        public const string Backend = "editor";
#elif ENABLE_IL2CPP
        public const string Backend = "il2cpp";
#else
        public const string Backend = "coreclr";
#endif

        public static int RunFromCommandLine()
        {
            UnityEngine.Debug.Log($"pybench entry point reached, backend {Backend}");
            string[] commandLine = Environment.GetCommandLineArgs();
            string? resultsPath = Argument(commandLine, "-pybench");
            if (resultsPath == null)
            {
                UnityEngine.Debug.LogError("pybench needs -pybench <results.csv>");
                return 2;
            }
            UnityEngine.Debug.Log($"pybench writing to {resultsPath}");
            int rounds = int.Parse(Argument(commandLine, "-pybench-rounds") ?? "3", CultureInfo.InvariantCulture);
            Run(resultsPath, rounds, Argument(commandLine, "-pybench-only"));
            UnityEngine.Debug.Log($"pybench done, results in {resultsPath}");
            return 0;
        }

        public static void Run(string resultsPath, int rounds, string? onlyScene)
        {
            var report = new List<string>();
            try
            {
                RunAll(report, rounds, onlyScene);
            }
            catch (Exception failure)
            {
                report.Add("error," + failure.ToString().Replace('\n', ' ').Replace(',', ';'));
            }
            File.WriteAllLines(resultsPath, report);
        }

        public static string? Argument(string[] commandLine, string name)
        {
            for (int i = 0; i < commandLine.Length - 1; i++) if (commandLine[i] == name) return commandLine[i + 1];
            return null;
        }

        static void RunAll(List<string> report, int rounds, string? onlyScene)
        {
            int defaultWorkers = JobsUtility.JobWorkerCount;
            UnityEngine.Debug.Log($"pybench job workers {defaultWorkers}");
            report.Add($"env,{SystemInfo.processorType.Replace(',', ' ')},{SystemInfo.processorCount} logical,{Application.unityVersion},burst {BurstCompiler.IsEnabled},default job workers {defaultWorkers},max job workers {JobsUtility.JobWorkerMaximumCount},backend {Backend}");
            report.Add("scene,engine,threads,round,dynamic bodies,ticks,first 30 ms,last 60 ms,median ms,p95 ms,max ms,check 1,value 1,check 2,value 2,check 3,value 3");
            int[] threadCounts = { 1, 4, defaultWorkers + 1 };
            var scenes = new[]
            {
                BenchScenes.Pile(1000, ShapeKind.Box),
                BenchScenes.Pile(10000, ShapeKind.Box),
                BenchScenes.Pile(10000, ShapeKind.Sphere),
                BenchScenes.Pyramid(20),
                BenchScenes.Tower(20),
                BenchScenes.Chains(50, 20)
            };
            foreach (int threads in threadCounts)
            {
                JobsUtility.JobWorkerCount = threads - 1;
                int pyWorkers = threads == defaultWorkers + 1 ? 0 : threads;
                foreach (var scene in scenes)
                {
                    if (onlyScene != null && !scene.Name.Contains(onlyScene)) continue;
                    for (int round = 0; round < rounds; round++)
                    {
                        bool pyFirst = (round & 1) == 0;
                        if (pyFirst) report.Add(StepRun(new PyRun(scene, pyWorkers, false), scene, threads, round));
                        report.Add(StepRun(new UnityPhysicsRun(scene, threads > 1), scene, threads, round));
                        if (!pyFirst) report.Add(StepRun(new PyRun(scene, pyWorkers, false), scene, threads, round));
                        if (scene.PySleepRow)
                        {
                            report.Add(StepRun(new PyRun(scene, pyWorkers, true), scene, threads, round));
                            report.Add(StepRun(new UnityPhysicsRun(scene, threads > 1, true), scene, threads, round));
                        }
                    }
                }
                if (onlyScene == null || "rays".Contains(onlyScene)) RayRuns(report, threads, pyWorkers, rounds);
                if (onlyScene == null || "batch".Contains(onlyScene)) RayBatchRuns(report, threads, pyWorkers, rounds);
            }
            JobsUtility.JobWorkerCount = defaultWorkers;
        }

        static string StepRun(IEngineRun run, SceneSpec scene, int threads, int round)
        {
            using (run)
            {
                UnityEngine.Debug.Log($"pybench start {scene.Name} {run.Engine} threads {threads} round {round}");
                int bodies = scene.Bodies.Length;
                var positions = new float3[bodies];
                var rotations = new quaternion[bodies];
                var previous = new float3[bodies];
                var times = new double[scene.Ticks];
                float worstJointError = 0f;
                int dynamicInEngine = 0;
                for (int tick = 0; tick < scene.Ticks; tick++)
                {
                    long started = Stopwatch.GetTimestamp();
                    run.Step();
                    times[tick] = (Stopwatch.GetTimestamp() - started) * 1e3 / Stopwatch.Frequency;
                    if (tick == 0) dynamicInEngine = run.DynamicBodiesInEngine;
                    if (tick % 100 == 0) UnityEngine.Debug.Log($"pybench tick {tick} {times[tick]:F3} ms");
                    if (scene.Check == SceneCheck.Chain)
                    {
                        run.ReadPoses(positions, rotations);
                        worstJointError = math.max(worstJointError, JointError(scene, positions, rotations, out _));
                    }
                    if (tick == scene.Ticks - 2)
                    {
                        run.ReadPoses(positions, rotations);
                        Array.Copy(positions, previous, bodies);
                    }
                }
                run.ReadPoses(positions, rotations);
                if (dynamicInEngine != scene.DynamicCount) return $"{scene.Name},{run.Engine},{threads},{round},error: engine has {dynamicInEngine} dynamic bodies of {scene.DynamicCount}";
                var sorted = (double[])times.Clone();
                Array.Sort(sorted);
                string checks = Checks(scene, positions, rotations, previous, worstJointError);
                return string.Join(",", scene.Name, run.Engine, threads, round, dynamicInEngine, scene.Ticks,
                    Ms(Mean(times, 0, 30)), Ms(Mean(times, scene.Ticks - 60, scene.Ticks)), Ms(sorted[scene.Ticks / 2]), Ms(sorted[scene.Ticks * 95 / 100]), Ms(sorted[scene.Ticks - 1]), checks);
            }
        }

        static string Checks(SceneSpec scene, float3[] positions, quaternion[] rotations, float3[] previous, float worstJointError)
        {
            float lowestCentre = float.MaxValue, fastest = 0f, furthest = 0f;
            int lost = 0;
            for (int i = 0; i < scene.Bodies.Length; i++)
            {
                if (!scene.Bodies[i].Dynamic) continue;
                float3 p = positions[i];
                if (!math.all(math.isfinite(p)) || p.y < 0.3f) lost++;
                lowestCentre = math.min(lowestCentre, p.y);
                fastest = math.max(fastest, math.length(p - previous[i]) * 60f);
                furthest = math.max(furthest, math.length(p - scene.Bodies[i].Pose.pos.ToUnity()));
            }
            switch (scene.Check)
            {
                case SceneCheck.Pile:
                    return $"lowest centre m,{F(lowestCentre)},bodies lost,{lost},max speed at end m/s,{F(fastest)}";
                case SceneCheck.Pyramid:
                case SceneCheck.Tower:
                    float3 top = positions[scene.TopBody] - scene.Bodies[scene.TopBody].Pose.pos.ToUnity();
                    return $"top box sideways drift m,{F(math.length(top.xz))},top box drop m,{F(-top.y)},most moved box m,{F(furthest)}";
                case SceneCheck.Chain:
                    JointError(scene, positions, rotations, out float meanAtEnd);
                    return $"worst joint gap m,{F(worstJointError)},mean joint gap at end m,{F(meanAtEnd)},max speed at end m/s,{F(fastest)}";
                default:
                    return ",,,,,";
            }
        }

        static float JointError(SceneSpec scene, float3[] positions, quaternion[] rotations, out float mean)
        {
            float worst = 0f, total = 0f;
            foreach (var joint in scene.Joints)
            {
                float3 onA = positions[joint.BodyA] + math.rotate(rotations[joint.BodyA], joint.AnchorA.ToUnity());
                float3 onB = joint.BodyB < 0 ? joint.AnchorB.ToUnity() : positions[joint.BodyB] + math.rotate(rotations[joint.BodyB], joint.AnchorB.ToUnity());
                float gap = math.length(onA - onB);
                if (!math.isfinite(gap)) gap = float.MaxValue;
                worst = math.max(worst, gap);
                total += gap;
            }
            mean = scene.Joints.Length > 0 ? total / scene.Joints.Length : 0f;
            return worst;
        }

        static void RayRuns(List<string> report, int threads, int pyWorkers, int rounds)
        {
            const int rayCount = 100000;
            var scene = BenchScenes.RayField(100);
            var startsManaged = new V3[rayCount];
            var endsManaged = new V3[rayCount];
            BenchScenes.Rays(rayCount, 100f, startsManaged, endsManaged);
            var starts = new NativeArray<float3>(rayCount, Allocator.Persistent);
            var ends = new NativeArray<float3>(rayCount, Allocator.Persistent);
            for (int i = 0; i < rayCount; i++)
            {
                starts[i] = startsManaged[i].ToUnity();
                ends[i] = endsManaged[i].ToUnity();
            }
            var pyHits = new NativeArray<RayResult>(rayCount, Allocator.Persistent);
            var unityHits = new NativeArray<RayResult>(rayCount, Allocator.Persistent);
            using (var py = new PyRun(scene, pyWorkers, false))
            using (var unity = new UnityPhysicsRun(scene, threads > 1))
            {
                py.Step();
                unity.Step();
                for (int round = 0; round < rounds; round++)
                {
                    report.Add(RayTiming(py, scene, starts, ends, pyHits, threads, round));
                    report.Add(RayTiming(unity, scene, starts, ends, unityHits, threads, round));
                }
                report.Add(RayAgreement(scene, starts, ends, pyHits, unityHits, threads));
            }
            starts.Dispose();
            ends.Dispose();
            pyHits.Dispose();
            unityHits.Dispose();
        }

        static unsafe void RayBatchRuns(List<string> report, int threads, int pyWorkers, int rounds)
        {
            var scene = BenchScenes.RayField(100);
            using var py = new PyRun(scene, pyWorkers, false);
            py.Step();
            foreach (int count in new[] { 256, 4096, 100000 })
            {
                var starts = new V3[count];
                var ends = new V3[count];
                BenchScenes.Rays(count, 100f, starts, ends);
                var inputs = new NativeArray<RayCastInput>(count, Allocator.Persistent);
                var oneCall = new NativeArray<RayCastHit>(count, Allocator.Persistent);
                var scheduled = new NativeArray<RayCastHit>(count, Allocator.Persistent);
                var perRay = new NativeArray<RayCastHit>(count, Allocator.Persistent);
                for (int i = 0; i < count; i++)
                {
                    V3 delta = ends[i] - starts[i];
                    float length = M.Length(delta);
                    inputs[i] = new RayCastInput { Origin = starts[i], Direction = delta * (1f / length), MaxDistance = length, Filter = Filter.Default, IgnoreBody = -1 };
                }
                var rays = (RayCastInput*)inputs.GetUnsafeReadOnlyPtr();
                var one = new PyRayOneCallJob { World = py.World, Inputs = rays, Hits = (RayCastHit*)oneCall.GetUnsafePtr(), Count = count };
                var single = new PyRayPerIndexJob { World = py.World, Inputs = rays, Hits = (RayCastHit*)perRay.GetUnsafePtr() };
                var batched = (RayCastHit*)scheduled.GetUnsafePtr();
                for (int round = 0; round < rounds; round++)
                {
                    report.Add(BatchTiming("py CastRays one call", () => one.Run(), oneCall, scene, threads, round));
                    report.Add(BatchTiming("py ScheduleRaycasts", () => PyJobs.ScheduleRaycasts(py.World, rays, batched, count).Complete(), scheduled, scene, threads, round));
                    report.Add(BatchTiming("py one job index per ray", () => single.Schedule(count, 64).Complete(), perRay, scene, threads, round));
                }
                int differentBits = 0, differentRays = 0;
                for (int i = 0; i < count; i++)
                {
                    RayCastHit a = oneCall[i], b = scheduled[i], c = perRay[i];
                    if (a.Body != b.Body || math.asuint(a.Distance) != math.asuint(b.Distance)) differentBits++;
                    if (a.Body != c.Body || math.abs(a.Distance - c.Distance) > 0.001f) differentRays++;
                }
                report.Add($"{count} batch rays into {scene.Name},agreement,{threads},0,{scene.DynamicCount},1,,,,,,scheduled differs from one call,{differentBits},per ray differs by body or over 1 mm,{differentRays},,");
                inputs.Dispose();
                oneCall.Dispose();
                scheduled.Dispose();
                perRay.Dispose();
            }
        }

        static string BatchTiming(string name, Action cast, NativeArray<RayCastHit> hits, SceneSpec scene, int threads, int round)
        {
            const int repeats = 9;
            var times = new double[repeats];
            cast();
            for (int r = 0; r < repeats; r++)
            {
                long started = Stopwatch.GetTimestamp();
                cast();
                times[r] = (Stopwatch.GetTimestamp() - started) * 1e3 / Stopwatch.Frequency;
            }
            Array.Sort(times);
            int hitCount = 0;
            for (int i = 0; i < hits.Length; i++) if (hits[i].Body >= 0) hitCount++;
            return string.Join(",", $"{hits.Length} batch rays into {scene.Name}", name, threads, round, scene.DynamicCount, 1, "", "", Ms(times[repeats / 2]), "", Ms(times[repeats - 1]), "rays that hit", hitCount, "", "", "", "");
        }

        static string RayTiming(IEngineRun run, SceneSpec scene, NativeArray<float3> starts, NativeArray<float3> ends, NativeArray<RayResult> hits, int threads, int round)
        {
            const int repeats = 9;
            var times = new double[repeats];
            run.CastRays(starts, ends, hits, threads);
            for (int r = 0; r < repeats; r++)
            {
                long started = Stopwatch.GetTimestamp();
                run.CastRays(starts, ends, hits, threads);
                times[r] = (Stopwatch.GetTimestamp() - started) * 1e3 / Stopwatch.Frequency;
            }
            Array.Sort(times);
            int hitCount = 0;
            for (int i = 0; i < hits.Length; i++) if (hits[i].Fraction >= 0f) hitCount++;
            return string.Join(",", $"{starts.Length} rays into {scene.Name}", run.Engine, threads, round, scene.DynamicCount, 1, "", "", Ms(times[repeats / 2]), "", Ms(times[repeats - 1]), "rays that hit", hitCount, "", "", "", "");
        }

        static string RayAgreement(SceneSpec scene, NativeArray<float3> starts, NativeArray<float3> ends, NativeArray<RayResult> pyHits, NativeArray<RayResult> unityHits, int threads)
        {
            int disagree = 0, both = 0, fractionOff = 0;
            float worstNormalAngle = 0f;
            for (int i = 0; i < pyHits.Length; i++)
            {
                bool pyHit = pyHits[i].Fraction >= 0f, unityHit = unityHits[i].Fraction >= 0f;
                if (pyHit != unityHit) { disagree++; continue; }
                if (!pyHit) continue;
                both++;
                float travel = math.abs(pyHits[i].Fraction - unityHits[i].Fraction) * math.length(ends[i] - starts[i]);
                if (travel > 0.01f) fractionOff++;
                else worstNormalAngle = math.max(worstNormalAngle, math.degrees(math.acos(math.clamp(math.dot(pyHits[i].Normal, unityHits[i].Normal), -1f, 1f))));
            }
            return string.Join(",", $"{pyHits.Length} rays into {scene.Name}", "agreement", threads, 0, scene.DynamicCount, 1, "", "", "", "", "", "hit in one engine only", disagree, "hit in both but more than 1 cm apart", $"{fractionOff} of {both}", "worst normal angle where they agree deg", F(worstNormalAngle));
        }

        static double Mean(double[] times, int start, int end)
        {
            double sum = 0;
            for (int i = start; i < end; i++) sum += times[i];
            return sum / (end - start);
        }

        static string Ms(double ms) => ms.ToString("F3", CultureInfo.InvariantCulture);

        static string F(float value) => value.ToString("F4", CultureInfo.InvariantCulture);
    }
}
