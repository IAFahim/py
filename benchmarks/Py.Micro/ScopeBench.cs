using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class ScopeBench
    {
        [Params(1000, 10000)]
        public int Bodies;

        World world;
        Scopes scopes;
        int frame;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(Bodies + 64);
            world.Gravity = V3.Zero;
            int sphere = world.Shapes.AddSphere(V3.Zero, 0.25f);
            for (int i = 0; i < Bodies; i++) world.AddDynamic(sphere, new Pose(Q.Identity, new V3(i % 100 * 2f, 0f, i / 100 * 2f)), 1f, Filter.Default);
            world.Step();
            scopes = Scopes.Create(Bodies * 2);
            for (int i = 0; i < 4; i++)
            {
                HoldMask();
                HoldGravityChanging();
                ChurnMask();
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            scopes.Dispose();
            world.Dispose();
        }

        [Benchmark]
        public void HoldMask()
        {
            world.Tick++;
            long until = world.Tick + 1;
            for (int b = 0; b < Bodies; b++) scopes.Begin(1, b, ScopeSlots.CollidesWith, ScopeOp.AndNot, 4u, until: until);
            world.ResolveScopes(ref scopes);
        }

        [Benchmark]
        public void HoldGravityChanging()
        {
            world.Tick++;
            long until = world.Tick + 1;
            float g = (frame++ & 1) == 0 ? 0.5f : 0.25f;
            for (int b = 0; b < Bodies; b++) scopes.BeginFloat(2, b, ScopeSlots.GravityFactor, ScopeOp.Set, g, until: until);
            world.ResolveScopes(ref scopes);
        }

        [Benchmark]
        public void ChurnMask()
        {
            world.Tick++;
            if ((frame++ & 1) == 0)
                for (int b = 0; b < Bodies; b++) scopes.Begin(3, b, ScopeSlots.CollidesWith, ScopeOp.AndNot, 8u);
            else
                for (int b = 0; b < Bodies; b++) scopes.End(3, b, ScopeSlots.CollidesWith);
            world.ResolveScopes(ref scopes);
        }

        [Benchmark]
        public void Idle() => world.ResolveScopes(ref scopes);

        [Benchmark]
        public void SetVelocityAlong()
        {
            for (int b = 0; b < Bodies; b++) world.SetVelocityAlong(b, V3.Up, 3f);
        }

        [Benchmark]
        public void AddAcceleration()
        {
            for (int b = 0; b < Bodies; b++) world.AddAcceleration(b, V3.Up);
            world.Pushes.Clear();
        }

        [Benchmark]
        public void AddForce()
        {
            for (int b = 0; b < Bodies; b++) world.AddForce(b, V3.Up);
        }
    }
}
