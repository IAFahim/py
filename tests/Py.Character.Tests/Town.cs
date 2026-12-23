using System.Runtime.InteropServices;
using Py;
using Py.Character;

namespace Py.Character.Tests;

public unsafe sealed class Town : IDisposable
{
    public Rig R = new Rig();
    public Buf<BasicInput> Inputs;
    public BasicRules Rules;
    public CharacterContext* Contexts;
    public int ContextCount;
    public long TickIndex;
    public int Lift;
    public int Spinner;
    public int Count;
    public int SplitChunk;
    public bool RebuildTree;
    public bool GenericQueries;
    public bool Backend;
    public bool Lod;

    public Town(int characters, int contexts)
    {
        ContextCount = contexts;
        Contexts = (CharacterContext*)NativeMemory.AlignedAlloc((nuint)(sizeof(CharacterContext) * contexts), 64);
        NativeMemory.Clear(Contexts, (nuint)(sizeof(CharacterContext) * contexts));
        for (int i = 0; i < contexts; i++) Contexts[i] = CharacterContext.Create(32, i);
        Inputs = new Buf<BasicInput>(characters);
        var p = StepParams.Default;
        p.StepHandling = true;
        p.MaxStepHeight = 0.5f;
        Rules = BasicRules.Create(Inputs);
        Rules.Base.StepAndSlope = p;

        int side = (int)MathF.Ceiling(MathF.Sqrt(characters));
        float span = side * 3f;
        R.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(span + 60f, 1f, span + 60f), Motion3.Static);
        float half = span * 0.5f + 4f;
        R.Box(new V3(0f, 2f, half), Q.Identity, new V3(span + 8f, 4f, 1f), Motion3.Static);
        R.Box(new V3(0f, 2f, -half), Q.Identity, new V3(span + 8f, 4f, 1f), Motion3.Static);
        R.Box(new V3(half, 2f, 0f), Q.Identity, new V3(1f, 4f, span + 8f), Motion3.Static);
        R.Box(new V3(-half, 2f, 0f), Q.Identity, new V3(1f, 4f, span + 8f), Motion3.Static);
        int cells = side / 2;
        for (int gx = 0; gx < cells; gx++)
            for (int gz = 0; gz < cells; gz++)
            {
                var c = new V3(-span * 0.5f + (gx + 0.5f) * 6f, 0f, -span * 0.5f + (gz + 0.5f) * 6f);
                switch ((gx * 7 + gz * 3) % 5)
                {
                    case 0: R.Box(c + new V3(1.5f, 0.15f, 1.5f), Q.Identity, new V3(1.2f, 0.3f, 1.2f), Motion3.Static); break;
                    case 1: R.Box(c + new V3(1.5f, 0f, 1.5f), Rig.Euler(20f, 30f, 0f), new V3(2f, 0.6f, 2f), Motion3.Static); break;
                    case 2: R.Box(c + new V3(1.5f, 0.4f, 1.5f), Rig.Euler(0f, 30f, 0f), new V3(0.8f, 0.8f, 0.8f), Motion3.Dynamic, mass: 2f); break;
                    case 3: R.Box(c + new V3(1.5f, 1f, 1.5f), Rig.Euler(0f, 45f, 0f), new V3(0.5f, 2f, 0.5f), Motion3.Static); break;
                }
            }
        Lift = R.Box(new V3(0f, -0.4f, -span * 0.5f - 2f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic, tracked: true);
        Spinner = R.Box(new V3(0f, -0.45f, 0f), Q.Identity, new V3(5f, 1f, 5f), Motion3.Kinematic, tracked: true);
        R.Mot(Spinner).Angular = V3.Up * 1.5f;

        for (int i = 0; i < characters; i++)
        {
            int x = i % side, z = i / side;
            var pos = new V3(-span * 0.5f + x * 3f + 0.75f, 0.3f + (i % 3) * 0.4f, -span * 0.5f + z * 3f + 0.75f);
            R.Character(pos, M.AxisAngle(V3.Up, i * 0.37f));
            Inputs.Add(default);
        }
        Rules.Inputs = Inputs;
        Count = characters;
    }

    static uint Mix(uint h)
    {
        h ^= h >> 16;
        h *= 0x7feb352du;
        h ^= h >> 15;
        h *= 0x846ca68bu;
        h ^= h >> 16;
        return h;
    }

    public void SetInputs()
    {
        uint phase = (uint)(TickIndex / 25);
        for (int i = 0; i < Count; i++)
        {
            uint h = Mix((uint)i * 0x9e3779b9u ^ phase * 0x85ebca6bu);
            float a = (h & 0xffff) * (M.Pi * 2f / 65536f);
            float mag = ((h >> 16) & 3) == 0 ? 0f : 1f;
            M.SinCos(a, out float sn, out float cs);
            Inputs.Ptr[i].Move = new V3(sn * mag, 0f, cs * mag);
            Inputs.Ptr[i].Jump = TickIndex % 25 == 0 && ((h >> 20) & 15) == 0;
        }
        float t = (TickIndex % 200) < 100 ? 1f : -1f;
        R.Mot(Lift).Linear = new V3(0f, 0f, 2f * t);
    }

    public void SetLod()
    {
        if (!Lod) return;
        M.SinCos(TickIndex * 0.01f, out float sn, out float cs);
        var view = new V3(sn * 12f, 0f, cs * 12f);
        for (int i = 0; i < Count; i++)
        {
            var d = R.S(i).Pose.pos - view;
            float sq = d.x * d.x + d.z * d.z;
            int every = i % 13 == 0 ? 8 : sq < 64f ? 1 : sq < 256f ? 2 : 4;
            R.System.SetUpdateEvery(i, every);
        }
    }

    public void Step(int batchSize = 0, int[]? order = null, int[]? assign = null)
    {
        SetInputs();
        SetLod();
        if (Backend)
        {
            StepBackend(batchSize);
            return;
        }
        R.PhysicsStep();
        if (SplitChunk > 0)
        {
            R.System.EnsureMaps(R.World);
            for (int start = (Count - 1) / SplitChunk * SplitChunk; start >= 0; start -= SplitChunk) R.System.BeginRange(start, Math.Min(Count, start + SplitChunk));
        }
        else R.System.BeginTick(R.World);
        if (batchSize <= 0) batchSize = Count;
        var generic = GenericWorld();
        int batches = (Count + batchSize - 1) / batchSize;
        for (int k = 0; k < batches; k++)
        {
            int b = order == null ? k : order[k];
            int ctx = assign == null ? 0 : assign[b];
            int start = b * batchSize, end = Math.Min(Count, start + batchSize);
            for (int i = start; i < end; i++)
            {
                var s = R.System.StepFor(R.W, R.Sys, Contexts + ctx, i, Rig.Dt);
                if (GenericQueries) CharacterUpdate.UpdateCharacter(ref Rules, ref generic, ref s);
                else CharacterUpdate.UpdateCharacter(ref Rules, ref R.Env, ref s);
            }
        }
        R.System.ApplyDeferredOrdered(ref R.World, Contexts, ContextCount);
        if (SplitChunk > 0)
            for (int start = (Count - 1) / SplitChunk * SplitChunk; start >= 0; start -= SplitChunk) R.System.WriteBack(ref R.World, start, Math.Min(Count, start + SplitChunk));
        else R.System.WriteBack(ref R.World);
        R.World.UpdateBroadphase();
        if (RebuildTree) R.World.RebuildBroadphase();
        TickIndex++;
    }

    void StepBackend(int batchSize)
    {
        var env = new QueriesCharacterWorld<WrappedWorldQueries>(new WrappedWorldQueries(R.W), R.Sys);
        var writer = new WorldBodyWriter(R.W);
        R.IntegrateDynamics(Rig.Dt);
        R.IntegrateKinematics(Rig.Dt);
        R.System.UpdatePlatforms(ref env);
        R.System.BeginTick();
        if (batchSize <= 0) batchSize = Count;
        for (int start = 0; start < Count; start += batchSize)
            R.System.UpdateRange(ref Rules, ref env, ref Contexts[(start / batchSize) % ContextCount], R.World.Materials, start, Math.Min(Count, start + batchSize), Rig.Dt);
        R.System.ApplyDeferredOrdered(ref writer, Contexts, ContextCount);
        R.System.WriteBack(ref writer, 0, Count);
        R.World.UpdateBroadphase();
        TickIndex++;
    }

    Buf<int> characterOfBody;

    QueriesCharacterWorld<WorldBodyQueries> GenericWorld()
    {
        var q = new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(R.W));
        if (!GenericQueries) return q;
        if (!characterOfBody.IsCreated) characterOfBody = new Buf<int>(R.World.Bodies.Length);
        characterOfBody.Resize(R.World.Bodies.Length);
        for (int b = 0; b < characterOfBody.Length; b++) characterOfBody.Ptr[b] = CharacterConstants.None;
        for (int i = 0; i < R.System.Bodies.Length; i++) characterOfBody.Ptr[R.System.Bodies.Ptr[i]] = i;
        q.BodyOfCharacter = R.System.Bodies.Ptr;
        q.CharacterOfBody = characterOfBody.Ptr;
        q.CharacterOfBodyCount = characterOfBody.Length;
        return q;
    }

    static ulong Add(ulong h, float f) => (h ^ (uint)BitConverter.SingleToInt32Bits(f)) * 1099511628211UL;
    static ulong Add(ulong h, int v) => (h ^ (uint)v) * 1099511628211UL;
    static ulong Add(ulong h, V3 v) => Add(Add(Add(h, v.x), v.y), v.z);
    static ulong Add(ulong h, Q q) => Add(Add(Add(Add(h, q.x), q.y), q.z), q.w);

    public ulong Digest()
    {
        ulong h = 14695981039346656037UL;
        ref var sys = ref R.System;
        for (int i = 0; i < sys.Count; i++)
        {
            ref var b = ref sys.States.Ptr[i];
            h = Add(h, b.Pose.pos);
            h = Add(h, b.Pose.rot);
            h = Add(h, b.RelativeVelocity);
            h = Add(h, b.ParentVelocity);
            h = Add(h, b.ParentLocalAnchorPoint);
            h = Add(h, b.GroundHit.Normal);
            h = Add(h, b.GroundHit.Body);
            h = Add(h, b.Parent);
            h = Add(h, b.IsGrounded ? 1 : 0);
            h = Add(h, sys.StatefulCounts.Ptr[i]);
        }
        ref var w = ref R.World;
        for (int i = 0; i < w.Bodies.Length; i++)
        {
            h = Add(h, w.Bodies.Ptr[i].Pose.pos);
            h = Add(h, w.Bodies.Ptr[i].Pose.rot);
            h = Add(h, w.Motions.Ptr[i].Linear);
            h = Add(h, w.Motions.Ptr[i].Angular);
        }
        return h;
    }

    public void Dispose()
    {
        for (int i = 0; i < ContextCount; i++) Contexts[i].Dispose();
        NativeMemory.AlignedFree(Contexts);
        Inputs.Dispose();
        characterOfBody.Dispose();
        R.Dispose();
    }
}

public unsafe struct WrappedWorldQueries : IBodyQueries
{
    public World* W;

    public WrappedWorldQueries(World* world) => W = world;

    public bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit> => W->CastRay(input, ref collector);
    public bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit> => W->CastShape(input, ref collector);
    public bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit> => W->Distance(input, ref collector);
    public void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector => W->OverlapAabb(box, filter, ref collector);
    public bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass) => BodyMath.GetBodyComponents(*W, body, out pose, out velocity, out mass);
    public bool IsDynamic(int body) => BodyMath.IsDynamic(*W, body);

    public bool BodyPose(int body, out Pose pose)
    {
        bool ok = (uint)body < (uint)W->Bodies.Length && W->Bodies.Ptr[body].IsAlive;
        pose = ok ? W->Bodies.Ptr[body].Pose : Pose.Identity;
        return ok;
    }

    public bool BodyDistance(int shape, in Pose pose, int body, float maxDistance, out float distance, out V3 normal)
    {
        distance = 0f;
        normal = default;
        if ((uint)body >= (uint)W->Bodies.Length) return false;
        ref var other = ref W->Bodies.Ptr[body];
        return Narrow.DistanceShape(W->Shapes, shape, pose, other.Shape, other.Pose, maxDistance, out distance, out _, out normal, out _);
    }
}
