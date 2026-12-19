using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class DestructionTests
{
    static readonly V3 WallHalf = new V3(2f, 1.5f, 0.25f);

    static World Ground(int capacity = 256)
    {
        var w = World.Create(capacity);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        return w;
    }

    static DestructibleDesc WallDesc()
    {
        var d = DestructibleDesc.Default(300f);
        d.Absorb = 30f;
        return d;
    }

    static int Wall(ref World w, ref Destructibles store, in DestructibleDesc desc, int nx = 4, int ny = 3, int nz = 1)
    {
        var f = Fracture.Bricks(ref w.Shapes, WallHalf, nx, ny, nz, 600f);
        int id = store.Add(ref w, f, new Pose(Q.Identity, new V3(0f, WallHalf.y, 0f)), desc);
        f.Dispose();
        return id;
    }

    static int Ball(ref World w, float mass, float speed)
    {
        int s = w.Shapes.AddSphere(V3.Zero, 0.4f);
        int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(0.3f, 1.2f, -4f)), mass, Filter.Default);
        w.MotionRef(b).Linear = new V3(0f, 0f, speed);
        return b;
    }

    static ulong Digest(in World w, in Destructibles d) => PyHash.Mix(w.Digest() ^ d.Digest());

    [Fact]
    public void BricksTileTheBoxWithFaceBonds()
    {
        var shapes = ShapeStore.Create();
        var f = Fracture.Bricks(ref shapes, new V3(2f, 1f, 0.5f), 4, 2, 2, 160f);
        try
        {
            Assert.Equal(16, f.Pieces.Length);
            Assert.Equal(3 * 2 * 2 + 4 * 1 * 2 + 4 * 2 * 1, f.Bonds.Length);
            float vol = 0f, mass = 0f;
            for (int i = 0; i < f.Pieces.Length; i++)
            {
                vol += f.Pieces.Ptr[i].Volume;
                mass += f.Pieces.Ptr[i].Mass;
            }
            Assert.InRange(vol, 8f * 0.9999f, 8f * 1.0001f);
            Assert.InRange(mass, 160f * 0.9999f, 160f * 1.0001f);
            Assert.Equal(ShapeType.Box, shapes[f.IntactShape].Type);
            for (int b = 0; b < f.Bonds.Length; b++)
            {
                ref var bond = ref f.Bonds.Ptr[b];
                var mid = (f.Pieces.Ptr[bond.A].Local.pos + f.Pieces.Ptr[bond.B].Local.pos) * 0.5f;
                Assert.True(M.Length(mid - bond.Point) < 1e-5f);
                Assert.True(bond.Area > 0f);
            }
        }
        finally
        {
            f.Dispose();
            shapes.Dispose();
        }
    }

    [Fact]
    public void VoronoiTilesTheBoxDeterministically()
    {
        var a = ShapeStore.Create();
        var b = ShapeStore.Create();
        var h = new V3(1.5f, 1f, 0.4f);
        var fa = Fracture.Voronoi(ref a, h, 32, 1234u, 96f);
        var fb = Fracture.Voronoi(ref b, h, 32, 1234u, 96f);
        try
        {
            Assert.Equal(32, fa.Pieces.Length);
            float vol = 0f, mass = 0f;
            for (int i = 0; i < fa.Pieces.Length; i++)
            {
                ref var p = ref fa.Pieces.Ptr[i];
                vol += p.Volume;
                mass += p.Mass;
                Assert.Equal(ShapeType.ConvexHull, a[p.Shape].Type);
                var bb = Aabb.Transform(p.Local, a[p.Shape].LocalBounds);
                Assert.True(bb.min.x >= -h.x - 1e-4f && bb.max.x <= h.x + 1e-4f);
                Assert.True(bb.min.y >= -h.y - 1e-4f && bb.max.y <= h.y + 1e-4f);
                Assert.True(bb.min.z >= -h.z - 1e-4f && bb.max.z <= h.z + 1e-4f);
            }
            float box = 8f * h.x * h.y * h.z;
            Assert.InRange(vol, box * 0.999f, box * 1.001f);
            Assert.InRange(mass, 96f * 0.999f, 96f * 1.001f);
            Assert.True(fa.Bonds.Length >= 32);
            Assert.Equal(fa.Bonds.Length, fb.Bonds.Length);
            Assert.Equal(a.Vertices.Length, b.Vertices.Length);
            for (int i = 0; i < a.Vertices.Length; i++) Assert.Equal(a.Vertices.Ptr[i], b.Vertices.Ptr[i]);
            for (int i = 0; i < fa.Pieces.Length; i++)
            {
                Assert.Equal(fa.Pieces.Ptr[i].Local, fb.Pieces.Ptr[i].Local);
                Assert.Equal(BitConverter.SingleToInt32Bits(fa.Pieces.Ptr[i].Mass), BitConverter.SingleToInt32Bits(fb.Pieces.Ptr[i].Mass));
            }
            var adj = new bool[32];
            for (int k = 0; k < fa.Bonds.Length; k++)
            {
                Assert.True(fa.Bonds.Ptr[k].A < fa.Bonds.Ptr[k].B);
                adj[fa.Bonds.Ptr[k].A] = adj[fa.Bonds.Ptr[k].B] = true;
            }
            Assert.All(adj, Assert.True);
        }
        finally
        {
            fa.Dispose();
            fb.Dispose();
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void HeavyFastBallBreaksTheWallAndASlowLightOneDoesNot()
    {
        foreach (var (mass, speed, breaks) in new[] { (150f, 15f, true), (1f, 3f, false) })
        {
            var w = Ground();
            var store = Destructibles.Create();
            try
            {
                int wall = Wall(ref w, ref store, WallDesc());
                int body = store[wall].Body;
                Ball(ref w, mass, speed);
                int brokeAt = -1;
                for (int i = 0; i < 90; i++)
                {
                    w.Step();
                    store.Update(ref w);
                    if (store.Breaks.Length > 0 && brokeAt < 0)
                    {
                        brokeAt = i;
                        Assert.Equal(wall, store.Breaks.Ptr[0].Destructible);
                        Assert.Equal(body, store.Breaks.Ptr[0].Body);
                        Assert.True(store.Breaks.Ptr[0].Impulse > 300f);
                    }
                }
                Assert.Equal(breaks, brokeAt >= 0);
                Assert.Equal(breaks ? DestructibleState.Broken : DestructibleState.Intact, store[wall].State);
                if (!breaks)
                {
                    Assert.True(w.BodyRef(body).IsAlive);
                    Assert.True(store[wall].Damage < store[wall].Threshold);
                    Assert.Equal(wall, store.Find(body));
                }
                else
                {
                    Assert.Equal(-1, store.Find(body));
                    for (int k = 0; k < store[wall].PieceCount; k++)
                    {
                        int pb = store.PieceBodies.Ptr[store[wall].FirstPiece + k];
                        Assert.True(w.BodyRef(pb).IsAlive && w.BodyRef(pb).IsDynamic);
                    }
                }
            }
            finally
            {
                store.Dispose();
                w.Dispose();
            }
        }
    }

    [Fact]
    public void BallPassesThroughTheBrokenWall()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            var desc = WallDesc();
            desc.PassThrough = 1f;
            Wall(ref w, ref store, desc);
            int ball = Ball(ref w, 150f, 15f);
            for (int i = 0; i < 60; i++)
            {
                w.Step();
                store.Update(ref w);
            }
            Assert.True(w.BodyRef(ball).Pose.pos.z > 1f, w.BodyRef(ball).Pose.pos.ToString());
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PiecesConserveMassAndMomentum()
    {
        var w = World.Create(64);
        w.Gravity = default;
        var store = Destructibles.Create();
        try
        {
            var desc = DestructibleDesc.Default(50f);
            desc.Dynamic = 1;
            desc.Scatter = 0f;
            var f = Fracture.Voronoi(ref w.Shapes, new V3(1f, 0.5f, 0.75f), 24, 99u, 120f);
            int id = store.Add(ref w, f, new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.2f, -0.4f))), new V3(0f, 5f, 0f)), desc);
            f.Dispose();
            int body = store[id].Body;
            w.MotionRef(body).Linear = new V3(3f, -1f, 2f);
            w.MotionRef(body).Angular = new V3(0.5f, 1.5f, -0.7f);
            w.Step();
            var p0 = w.MotionRef(body).Linear * 120f;
            var w0 = w.MotionRef(body).Angular;
            store.Hit(new DestructionHit { Body = body, Point = w.BodyRef(body).Pose.pos, Impulse = 100f });
            store.Update(ref w);
            Assert.Equal(DestructibleState.Broken, store[id].State);
            float mass = 0f;
            var p = default(V3);
            for (int k = 0; k < store[id].PieceCount; k++)
            {
                int pb = store.PieceBodies.Ptr[store[id].FirstPiece + k];
                float m = 1f / w.MotionRef(pb).InvMass;
                mass += m;
                p += w.MotionRef(pb).Linear * m;
                Assert.Equal(w0, w.MotionRef(pb).Angular);
            }
            Assert.InRange(mass, 120f * 0.999f, 120f * 1.001f);
            Assert.True(M.Length(p - p0) < 0.03f * M.Length(p0), $"{p} vs {p0}");
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PiecesFallAndSettle()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            var desc = WallDesc();
            desc.Scatter = 1f;
            int id = Wall(ref w, ref store, desc);
            store.Hit(new DestructionHit { Body = store[id].Body, Point = new V3(0f, 2.5f, -0.25f), Impulse = 6000f });
            store.Update(ref w);
            Assert.Equal(DestructibleState.Broken, store[id].State);
            float before = Height(w, store, id);
            for (int i = 0; i < 600; i++)
            {
                w.Step();
                store.Update(ref w);
            }
            for (int k = 0; k < store[id].PieceCount; k++)
            {
                int pb = store.PieceBodies.Ptr[store[id].FirstPiece + k];
                var pos = w.BodyRef(pb).Pose.pos;
                Assert.True(pos.y > 0.2f && pos.y < 3f, pos.ToString());
                Assert.True(w.IsSleeping(pb) || M.Length(w.MotionRef(pb).Linear) < 0.05f, w.MotionRef(pb).Linear.ToString());
            }
            Assert.True(Height(w, store, id) < before - 0.3f);
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    static float Height(in World w, in Destructibles store, int id)
    {
        float h = 0f;
        for (int k = 0; k < store[id].PieceCount; k++) h += w.Bodies.Ptr[store.PieceBodies.Ptr[store[id].FirstPiece + k]].Pose.pos.y;
        return h / store[id].PieceCount;
    }

    static void Scene(out World w, out Destructibles store)
    {
        w = Ground(512);
        store = Destructibles.Create();
        var desc = WallDesc();
        for (int i = 0; i < 3; i++)
        {
            var f = Fracture.Voronoi(ref w.Shapes, WallHalf, 12, (ulong)(7 + i), 600f);
            store.Add(ref w, f, new Pose(Q.Identity, new V3(i * 6f, WallHalf.y, 0f)), desc);
            f.Dispose();
        }
        var crate = DestructibleDesc.Default(40f);
        crate.Dynamic = 1;
        var cf = Fracture.Bricks(ref w.Shapes, new V3(0.5f), 2, 2, 2, 20f);
        store.Add(ref w, cf, new Pose(Q.Identity, new V3(3f, 0.5f, 3f)), crate);
        cf.Dispose();
        int s = w.Shapes.AddSphere(V3.Zero, 0.4f);
        for (int i = 0; i < 3; i++)
        {
            int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(i * 6f + 0.2f * i, 1.2f, -4f - i)), i == 1 ? 2f : 150f, Filter.Default);
            w.MotionRef(b).Linear = new V3(0f, 0f, 15f);
        }
        int k = w.AddDynamic(s, new Pose(Q.Identity, new V3(3f, 0.6f, -3f)), 60f, Filter.Default);
        w.MotionRef(k).Linear = new V3(0f, 0f, 12f);
    }

    static void Tick(ref World w, ref Destructibles store, int workers)
    {
        w.Step(workers);
        store.Update(ref w);
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameDigests()
    {
        Scene(out var a, out var sa);
        Scene(out var b, out var sb);
        try
        {
            int broke = 0;
            for (int i = 0; i < 240; i++)
            {
                Tick(ref a, ref sa, 1);
                Tick(ref b, ref sb, 4);
                broke += sa.Breaks.Length;
                Assert.Equal(sa.Breaks.Length, sb.Breaks.Length);
                Assert.Equal(Digest(a, sa), Digest(b, sb));
            }
            Assert.True(broke >= 3, broke.ToString());
        }
        finally
        {
            sa.Dispose();
            sb.Dispose();
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void RestoreBeforeAndAfterTheBreakResimulatesBitForBit()
    {
        Scene(out var w, out var store);
        byte* ws = null, ds = null, wa = null, da = null;
        try
        {
            for (int i = 0; i < 5; i++) Tick(ref w, ref store, 1);
            ws = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            ds = (byte*)NativeMemory.Alloc((nuint)store.SnapshotSize);
            w.Capture(ws);
            store.Capture(ds);
            const int length = 200;
            var digests = new ulong[length];
            var pieceIds = new int[store.PieceBodies.Length];
            int after = -1;
            for (int i = 0; i < length; i++)
            {
                Tick(ref w, ref store, 1);
                digests[i] = Digest(w, store);
                if (after < 0 && store[0].State == DestructibleState.Broken && i > 40)
                {
                    after = i;
                    wa = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
                    da = (byte*)NativeMemory.Alloc((nuint)store.SnapshotSize);
                    w.Capture(wa);
                    store.Capture(da);
                }
            }
            Assert.True(after > 0);
            for (int i = 0; i < pieceIds.Length; i++) pieceIds[i] = store.PieceBodies.Ptr[i];
            w.Restore(ws);
            store.Restore(ds);
            Assert.Equal(DestructibleState.Intact, store[0].State);
            for (int i = 0; i < length; i++)
            {
                Tick(ref w, ref store, i % 2 == 0 ? 1 : 4);
                Assert.Equal(digests[i], Digest(w, store));
            }
            for (int i = 0; i < pieceIds.Length; i++) Assert.Equal(pieceIds[i], store.PieceBodies.Ptr[i]);
            w.Restore(wa);
            store.Restore(da);
            Assert.Equal(DestructibleState.Broken, store[0].State);
            for (int k = 0; k < store[0].PieceCount; k++) Assert.True(w.BodyRef(store.PieceBodies.Ptr[store[0].FirstPiece + k]).IsAlive);
            for (int i = after + 1; i < length; i++)
            {
                Tick(ref w, ref store, 1);
                Assert.Equal(digests[i], Digest(w, store));
            }
        }
        finally
        {
            NativeMemory.Free(ws);
            NativeMemory.Free(ds);
            NativeMemory.Free(wa);
            NativeMemory.Free(da);
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PiecesReuseFreedBodyIdsInAscendingOrder()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            int s = w.Shapes.AddSphere(V3.Zero, 0.2f);
            var filler = new int[6];
            for (int i = 0; i < filler.Length; i++) filler[i] = w.AddDynamic(s, new Pose(Q.Identity, new V3(20f + i, 0.2f, 20f)), 1f, Filter.Default);
            int id = Wall(ref w, ref store, WallDesc(), 2, 2, 1);
            int intact = store[id].Body;
            w.Remove(filler[4]);
            w.Remove(filler[1]);
            int top = w.BodyCount;
            store.Hit(new DestructionHit { Body = intact, Point = new V3(0f, 1.5f, 0f), Impulse = 1000f });
            store.Update(ref w);
            var expect = new[] { filler[1], filler[4], intact, top };
            Array.Sort(expect, 0, 3);
            for (int k = 0; k < 4; k++) Assert.Equal(expect[k], store.PieceBodies.Ptr[store[id].FirstPiece + k]);
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void BondedAnchoredWallOnlyLosesThePiecesNearTheHit()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            var desc = WallDesc();
            desc.Bonded = 1;
            desc.Anchored = 1;
            desc.BondStrength = 1400f;
            desc.AnchorStrength = 500f;
            desc.Reach = 0.5f;
            desc.Scatter = 1f;
            int id = Wall(ref w, ref store, desc, 6, 4, 1);
            int joints = w.Joints.Length;
            var hit = new V3(-1.5f, 2.6f, -0.25f);
            store.Hit(new DestructionHit { Body = store[id].Body, Point = hit, Impulse = 1500f });
            store.Update(ref w);
            Assert.True(w.Joints.Length > joints);
            var start = new V3[store[id].PieceCount];
            for (int k = 0; k < start.Length; k++) start[k] = w.BodyRef(store.PieceBodies.Ptr[store[id].FirstPiece + k]).Pose.pos;
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                store.Update(ref w);
            }
            int moved = 0, stayed = 0;
            for (int k = 0; k < start.Length; k++)
            {
                var pos = w.BodyRef(store.PieceBodies.Ptr[store[id].FirstPiece + k]).Pose.pos;
                float shift = M.Length(pos - start[k]);
                if (M.Length(start[k] - hit) > 2.5f) Assert.True(shift < 0.05f, $"{k} {shift}");
                if (shift > 0.3f) moved++;
                else stayed++;
            }
            Assert.True(moved >= 1 && moved < start.Length / 2, $"{moved} {stayed}");
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ExplosionBreaksOnlyWhatIsInRange()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            var desc = WallDesc();
            var f = Fracture.Bricks(ref w.Shapes, new V3(0.5f), 2, 2, 2, 50f);
            int near = store.Add(ref w, f, new Pose(Q.Identity, new V3(2f, 0.5f, 0f)), desc);
            int far = store.Add(ref w, f, new Pose(Q.Identity, new V3(12f, 0.5f, 0f)), desc);
            f.Dispose();
            store.Explode(w, new Explosion { Center = new V3(0f, 0.5f, 0f), Radius = 5f, InnerRadius = 1f, Impulse = 2000f, Falloff = Falloff.Linear, Filter = Filter.Default });
            Assert.Equal(1, store.Hits.Length);
            store.Update(ref w);
            Assert.Equal(DestructibleState.Broken, store[near].State);
            Assert.Equal(DestructibleState.Intact, store[far].State);
            Assert.Equal(0, store.Hits.Length);
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void RepairRemovesPiecesAndRestoresTheIntactBody()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            int id = Wall(ref w, ref store, WallDesc());
            int alive = Alive(w);
            store.Hit(new DestructionHit { Body = store[id].Body, Point = new V3(0f, 1.5f, 0f), Impulse = 1000f });
            store.Update(ref w);
            Assert.Equal(alive - 1 + 12, Alive(w));
            store.Repair(ref w, id, new Pose(Q.Identity, new V3(0f, WallHalf.y, 0f)));
            Assert.Equal(alive, Alive(w));
            Assert.Equal(DestructibleState.Intact, store[id].State);
            Assert.Equal(0f, store[id].Damage);
            Assert.Equal(id, store.Find(store[id].Body));
            Assert.True((w.BodyRef(store[id].Body).Flags & BodyFlags.ReportContacts) != 0);
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    static int Alive(in World w)
    {
        int n = 0;
        for (int i = 0; i < w.BodyCount; i++)
            if (w.Bodies.Ptr[i].IsAlive) n++;
        return n;
    }

    [Fact]
    public void ContactDamageAccumulatesAcrossHits()
    {
        var w = Ground();
        var store = Destructibles.Create();
        try
        {
            var desc = WallDesc();
            int id = Wall(ref w, ref store, desc);
            int body = store[id].Body;
            store.Hit(new DestructionHit { Body = body, Point = default, Impulse = 20f });
            store.Update(ref w);
            Assert.Equal(0f, store[id].Damage);
            store.Hit(new DestructionHit { Body = body, Point = default, Impulse = 200f });
            store.Update(ref w);
            Assert.Equal(170f, store[id].Damage);
            Assert.Equal(DestructibleState.Intact, store[id].State);
            store.Hit(new DestructionHit { Body = body, Point = default, Impulse = 100f });
            store.Hit(new DestructionHit { Body = body, Point = default, Impulse = 90f });
            store.Update(ref w);
            Assert.Equal(DestructibleState.Broken, store[id].State);
        }
        finally
        {
            store.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void UpdateAllocatesNothingWarmWithAndWithoutBreaks()
    {
        var w = Ground(4096);
        var store = Destructibles.Create(1100, 1100 * 8);
        byte* snap = null;
        try
        {
            var f = Fracture.Bricks(ref w.Shapes, new V3(0.5f), 2, 2, 2, 20f);
            for (int i = 0; i < 1000; i++) store.Add(ref w, f, new Pose(Q.Identity, new V3((i % 32) * 1.5f, 0.5f, (i / 32) * 1.5f)), DestructibleDesc.Default(100f));
            f.Dispose();
            store.Reserve(1100, 1100 * 8, 64);
            snap = (byte*)NativeMemory.Alloc((nuint)(store.SnapshotSize + 4096));
            for (int i = 0; i < 3; i++)
            {
                w.Step();
                store.Update(ref w);
            }
            store.Hit(new DestructionHit { Body = store[999].Body, Point = default, Impulse = 50f });
            store.Update(ref w);
            store.Hit(new DestructionHit { Body = store[998].Body, Point = default, Impulse = 500f });
            store.Update(ref w);
            int breaks = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++)
            {
                store.Hit(new DestructionHit { Body = store[i].Body, Point = default, Impulse = 50f });
                store.Update(ref w);
            }
            for (int i = 20; i < 30; i++)
            {
                store.Hit(new DestructionHit { Body = store[i].Body, Point = default, Impulse = 500f });
                store.Update(ref w);
                breaks += store.Breaks.Length;
            }
            store.Explode(w, new Explosion { Center = new V3(40f, 0.5f, 40f), Radius = 3f, Impulse = 10f, Filter = Filter.Default });
            store.Update(ref w);
            store.Capture(snap);
            ulong digest = store.Digest();
            store.Restore(snap);
            ulong again = store.Digest();
            int found = store.Find(store[500].Body);
            store.RemovePieces(ref w, 20);
            store.Repair(ref w, 21, new Pose(Q.Identity, new V3(60f, 0.5f, 60f)));
            long used = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(10, breaks);
            Assert.Equal(500, found);
            Assert.Equal(digest, again);
            Assert.Equal(0L, used);
        }
        finally
        {
            NativeMemory.Free(snap);
            store.Dispose();
            w.Dispose();
        }
    }
}
