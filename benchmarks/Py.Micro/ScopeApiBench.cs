using BenchmarkDotNet.Attributes;
using Py.Character;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class ScopeApiBench
    {
        World world;
        Scopes scopes;
        Scopes copy;
        Buf<int> refresh;
        Buf<CharacterProperties> props;
        CharacterSystem characters;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(64);
            world.Gravity = V3.Zero;
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.25f);
            for (int i = 0; i < 16; i++) world.AddDynamic(sphere, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, Filter.Default);
            world.Step();
            scopes = Scopes.Create(64);
            copy = Scopes.Create(64);
            for (int b = 0; b < 16; b++)
            {
                scopes.Begin(1, b, ScopeSlots.CollidesWith, ScopeOp.AndNot, 4u);
                scopes.BeginFloat(2, b, ScopeSlots.GravityFactor, ScopeOp.Set, 0.5f);
            }
            world.ResolveScopes(ref scopes);
            refresh = new Buf<int>(64);
            props = new Buf<CharacterProperties>(4);
            props.Resize(4);
            characters = CharacterSystem.Create(16);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            characters.Dispose();
            props.Dispose();
            refresh.Dispose();
            copy.Dispose();
            scopes.Dispose();
            world.Dispose();
        }

        [Benchmark]
        public int CreateAndDispose()
        {
            var s = Scopes.Create(16);
            int n = s.Count;
            s.Dispose();
            return n;
        }

        [Benchmark]
        public float FloatRoundTrip() => Scopes.BitsFloat(Scopes.FloatBits(0.75f));

        [Benchmark]
        public uint GroupAndFold()
        {
            int n = scopes.Active.Length;
            int start = Scopes.GroupStart(scopes.Active.Ptr, n, 3, ScopeSlots.CollidesWith);
            int end = Scopes.GroupEnd(scopes.Active.Ptr, n, start, 3, ScopeSlots.CollidesWith);
            return Scopes.Fold(scopes.Active.Ptr + start, end - start, uint.MaxValue);
        }

        [Benchmark]
        public int EndByKey()
        {
            scopes.Begin(9, 0, ScopeSlots.LinearDamping, ScopeOp.Set, 1u);
            return scopes.End(9);
        }

        [Benchmark]
        public int EndByTarget()
        {
            scopes.Begin(10, 15, ScopeSlots.GroupIndex, ScopeOp.Set, 1u);
            return scopes.EndTarget(15);
        }

        [Benchmark]
        public int ForgetTarget()
        {
            scopes.Begin(11, 14, ScopeSlots.GroupIndex, ScopeOp.Set, 1u);
            scopes.Forget(14);
            return scopes.Count;
        }

        [Benchmark]
        public int ClearCopy()
        {
            scopes.CopyTo(ref copy);
            copy.Clear();
            return copy.Count;
        }

        [Benchmark]
        public int SettleNow()
        {
            scopes.Settle(world.Tick);
            return scopes.Touched.Length;
        }

        [Benchmark]
        public int ResolveIntoWorld()
        {
            scopes.Settle(world.Tick);
            fixed (World* w = &world)
            fixed (Buf<int>* r = &refresh)
            {
                var sink = new WorldScopeSink { World = w, Refresh = r };
                scopes.Resolve(ref sink, 0, ScopeSlots.BodyEnd);
            }
            int n = refresh.Length;
            refresh.Clear();
            return n;
        }

        [Benchmark]
        public uint ReadAndWriteWorld()
        {
            fixed (World* w = &world)
            fixed (Buf<int>* r = &refresh)
            {
                var sink = new WorldScopeSink { World = w, Refresh = r };
                uint v = sink.Read(3, ScopeSlots.CollidesWith);
                sink.Write(3, ScopeSlots.CollidesWith, v);
                refresh.Clear();
                return v;
            }
        }

        [Benchmark]
        public uint ReadAndWriteCharacter()
        {
            var sink = new CharacterScopeSink { Props = props.Ptr, Count = props.Length };
            uint v = sink.Read(1, ScopeSlots.CharacterMass);
            sink.Write(1, ScopeSlots.CharacterMass, v);
            return v;
        }

        [Benchmark]
        public int ResolveCharacters()
        {
            characters.ResolveScopes(ref scopes, world.Tick);
            return scopes.Touched.Length;
        }

        [Benchmark]
        public float Values()
        {
            uint mask = scopes.Value(5, ScopeSlots.CollidesWith, uint.MaxValue);
            float g = scopes.Value(5, ScopeSlots.GravityFactor, 1f);
            return scopes.Holds(5, ScopeSlots.CollidesWith) ? g + mask : g;
        }

        [Benchmark]
        public ulong DigestScopes() => scopes.Digest();

        [Benchmark]
        public void RefreshOne() => world.RefreshBody(7);

        [Benchmark]
        public V3 KickAlong()
        {
            var v = Kicks.SetAlong(new V3(1f, -2f, 0f), V3.Up, 5f);
            return Kicks.AtLeastAlong(v, V3.Up, 3f);
        }
    }
}
