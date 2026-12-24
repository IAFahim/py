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
        static readonly float[] Heights = new float[33 * 33];
        static readonly ushort[] Cells = new ushort[32 * 32];
        static readonly ushort[] ChildSurfaces = { 1, 0, 2, 2 };
        World world;
        ChildShape[] children = null!;
        int mesh;
        int heightfield;
        int compound;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create();
            mesh = world.Shapes.AddMesh(Vertices, Indices, Materials);
            Cells[0] = 1;
            heightfield = world.Shapes.AddHeightfield(Heights, 33, 33, new V3(1f), Cells);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            children = new ChildShape[ChildSurfaces.Length];
            for (int i = 0; i < children.Length; i++)
                children[i] = new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(i, 0, 0)) };
            compound = world.Shapes.AddCompound(children, ChildSurfaces);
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
        public ushort HitMaterialHeightfield() => world.Shapes.HitMaterial(heightfield, 1, 0);

        [Benchmark]
        public ushort HitMaterialCompound() => world.Shapes.HitMaterial(compound, 0, 0);

        [Benchmark]
        public int AddHeightfield()
        {
            using var store = ShapeStore.Create();
            return store.AddHeightfield(Heights, 33, 33, new V3(1f));
        }

        [Benchmark]
        public int AddHeightfieldWithMaterials()
        {
            using var store = ShapeStore.Create();
            return store.AddHeightfield(Heights, 33, 33, new V3(1f), Cells);
        }

        [Benchmark]
        public int AddCompound()
        {
            using var store = ShapeStore.Create();
            store.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            return store.AddCompound(children);
        }

        [Benchmark]
        public int AddCompoundWithMaterials()
        {
            using var store = ShapeStore.Create();
            store.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            return store.AddCompound(children, ChildSurfaces);
        }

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
