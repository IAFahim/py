using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class SurfaceMaterialBench
    {
        static readonly V3[] Vertices =
        {
            new V3(0, 0, 0), new V3(1, 0, 0), new V3(0, 1, 0), new V3(0, 0, 1)
        };

        static readonly int[] Indices = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };
        static readonly ushort[] Materials = { 1, 0, 2, 2 };
        World world;
        int mesh;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create();
            mesh = world.Shapes.AddMesh(Vertices, Indices, Materials);
            for (int i = 0; i < 64; i++) world.AddMaterial(Material.Default);
            for (ushort i = 1; i <= 64; i++) world.SetMaterialPair(0, i, 0.3f, 0.4f);
        }

        [GlobalCleanup]
        public void Cleanup() => world.Dispose();

        [Benchmark]
        public int AddMeshWithMaterials()
        {
            var store = ShapeStore.Create();
            try
            {
                return store.AddMesh(Vertices, Indices, Materials);
            }
            finally
            {
                store.Dispose();
            }
        }

        [Benchmark]
        public int AddClosedMeshWithMaterials()
        {
            var store = ShapeStore.Create();
            try
            {
                return store.AddClosedMesh(Vertices, Indices, Materials);
            }
            finally
            {
                store.Dispose();
            }
        }

        [Benchmark]
        public ushort HitMaterial() => world.Shapes.HitMaterial(mesh, 3, 0);

        [Benchmark]
        public void SetMaterialPair() => world.SetMaterialPair(32, 0, 0.4f, 0.3f);

        [Benchmark]
        public float TryGetMaterialPair()
        {
            world.TryGetMaterialPair(32, 0, out float friction, out float restitution);
            return friction + restitution;
        }

        [Benchmark]
        public bool RemoveMaterialPair()
        {
            world.SetMaterialPair(0, 32, 0.3f, 0.4f);
            return world.RemoveMaterialPair(32, 0);
        }
    }
}
