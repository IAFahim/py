using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Flags]
    public enum ClothFlags : int
    {
        None = 0,
        Couple = 1,
        Swept = 2,
        OneSided = 4
    }

    [Serializable]
    public struct ClothBatch
    {
        public int Start;
        public int Count;
    }

    public unsafe partial struct Cloth
    {
        public readonly int BatchCount => colored == Links.Length && coloredLength == length ? batches.Length : 0;

        public readonly ClothBatch Batch(int k) => batches.Ptr[k];

        public int Color()
        {
            int n = Links.Length;
            if (colored == n && coloredLength == length) return batches.Length;
            batches.Clear();
            stamps.Resize(length);
            ColorLinks(Links.Ptr, n, stamps.Ptr, length, ref batches);
            colored = n;
            coloredLength = length;
            return batches.Length;
        }

        public int Recolor()
        {
            colored = -1;
            return Color();
        }

        public static void ColorLinks(ClothLink* links, int count, int* stamp, int particles, ref Buf<ClothBatch> batches)
        {
            if (particles > 0) new Span<int>(stamp, particles).Clear();
            int cur = 0, start = 0;
            for (int k = 0; k < count; k++)
            {
                int a = links[k].A, b = links[k].B;
                if (cur == 0 || stamp[a] == cur || stamp[b] == cur)
                {
                    if (cur > 0) batches.Add(new ClothBatch { Start = start, Count = k - start });
                    cur++;
                    start = k;
                }
                stamp[a] = cur;
                stamp[b] = cur;
            }
            if (count > start) batches.Add(new ClothBatch { Start = start, Count = count - start });
        }

        public ClothJob Begin(in World world, float dt, int substeps, V3 wind, in VolumeSet volumes)
        {
            var job = Begin(world, dt, substeps, wind);
            if (volumes.Wind.Length == 0) return job;
            chunkWind.Resize(job.Chunks);
            job.ChunkWind = chunkWind.Ptr;
            job.WindVolumes = volumes.Wind.Ptr;
            job.WindVolumeCount = volumes.Wind.Length;
            return job;
        }

        public void Couple(ref ClothJob job, in World world)
        {
            int coupled = 0;
            couples.Resize(job.Chunks * MaxCandidates);
            for (int c = 0; c < job.Chunks; c++)
            {
                var cand = job.Candidates + c * MaxCandidates;
                var mark = couples.Ptr + c * MaxCandidates;
                for (int k = 0, n = job.CandidateCount[c]; k < n; k++)
                {
                    mark[k] = 0;
                    if (!Movable(world, cand[k].Body)) continue;
                    mark[k] = Proxy(world, cand[k].Body) + 1;
                    coupled++;
                }
            }
            job.Coupled = coupled;
            job.Couples = couples.Ptr;
            job.Bodies = bodies.Ptr;
            job.BodyCount = bodies.Length;
        }

        static bool Movable(in World world, int body)
        {
            ref var b = ref world.Bodies.Ptr[body];
            return b.IsAlive && b.IsDynamic && (b.Flags & BodyFlags.Kinematic) == 0 && (b.Mode & Modes.Frozen) == 0 && world.Motions.Ptr[body].InvMass > 0f;
        }

        public static void SortPushes(Push* pushes, int count)
        {
            for (int i = 1; i < count; i++)
            {
                var p = pushes[i];
                int k = i - 1;
                for (; k >= 0 && pushes[k].Body > p.Body; k--) pushes[k + 1] = pushes[k];
                pushes[k + 1] = p;
            }
        }
    }

    public static unsafe partial class ClothKernels
    {
        public static V3 SampleWind(WindVolume* volumes, int count, in Filter filter, V3 point, V3 wind)
        {
            for (int k = 0; k < count; k++)
            {
                ref var v = ref volumes[k];
                if (v.Region.Contains(point) && Filter.IsEnabled(v.Filter, filter)) wind += v.Velocity;
            }
            return wind;
        }

        static void IntegrateWind(in ClothJob j, int start, int end)
        {
            int i = start;
            while (i < end)
            {
                int c = i / Cloth.Chunk;
                int e = M.Min((c + 1) * Cloth.Chunk, end);
                Integrate(j.PosX + i, j.PosY + i, j.PosZ + i, j.PrevX + i, j.PrevY + i, j.PrevZ + i, j.VelX + i, j.VelY + i, j.VelZ + i, j.W + i, j.Gravity, j.ChunkWind[c], j.Drag, j.Damp, j.H, e - i);
                i = e;
            }
        }

        public static void SolveColored(in ClothJob j, int ranges)
        {
            if (j.BatchCount == 0 || ranges <= 1)
            {
                Solve(j);
                return;
            }
            for (int k = 0; k < j.BatchCount; k++)
            {
                int s = j.Batches[k].Start, n = j.Batches[k].Count;
                for (int r = 0; r < ranges; r++) SolveLinks(j, s + (int)((long)n * r / ranges), s + (int)((long)n * (r + 1) / ranges));
                SolveWeldLinks(j, s, s + n);
            }
            SolveRest(j);
        }

        [SkipLocalsInit]
        public static void SolveLinks(in ClothJob j, int start, int end)
        {
            float* px = j.PosX, py = j.PosY, pz = j.PosZ, w = j.W;
            float ih2 = j.InvH2;
            for (int k = start; k < end; k++)
            {
                var l = j.Links + k;
                int a = l->A, b = l->B;
                float wa = w[a], wb = w[b];
                if (wa < 0f || wb < 0f) continue;
                float dx = px[a] - px[b];
                float dy = py[a] - py[b];
                float dz = pz[a] - pz[b];
                float d2 = dx * dx + dy * dy + dz * dz;
                if (!(d2 > 1e-18f)) continue;
                float len = MathF.Sqrt(d2);
                float c = len - l->Rest;
                float den = wa + wb + l->Compliance * ih2;
                if (!(den > 0f)) continue;
                float s = -c / (den * len);
                float sa = wa * s, sb = wb * s;
                px[a] += dx * sa;
                py[a] += dy * sa;
                pz[a] += dz * sa;
                px[b] -= dx * sb;
                py[b] -= dy * sb;
                pz[b] -= dz * sb;
            }
        }

        public static void SolveWeldLinks(in ClothJob j, int start, int end)
        {
            if (j.WeldCount == 0) return;
            float ih2 = j.InvH2;
            for (int k = start; k < end; k++)
            {
                var l = j.Links + k;
                if (j.W[l->A] < 0f || j.W[l->B] < 0f) LinkWeld(j, *l, ih2, false);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 Turn(in ClothBody b, V3 v) => b.InertiaRot * (b.InvInertia * (M.Conjugate(b.InertiaRot) * v));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float BodyInv(in ClothBody b, V3 arm, V3 n)
        {
            var rn = M.Cross(arm, n);
            return b.InvMass + M.Dot(rn, Turn(b, rn));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void BodyApply(ref ClothBody b, V3 arm, V3 p, float invH)
        {
            var rp = M.Cross(arm, p);
            b.Com += p * b.InvMass;
            b.Rot = M.Integrate(b.Rot, Turn(b, rp), 1f);
            b.Impulse += p * invH;
            b.AngularImpulse += rp * invH;
        }

        [SkipLocalsInit]
        public static void CollideCoupled(in ClothJob j, in World world)
        {
            if (j.Couples == null) return;
            float mu = j.Friction;
            bool one = (j.Flags & ClothFlags.OneSided) != 0;
            for (int c = 0; c < j.Chunks; c++)
            {
                int n = j.CandidateCount[c];
                var cand = j.Candidates + c * Cloth.MaxCandidates;
                var couples = j.Couples + c * Cloth.MaxCandidates;
                bool any = false;
                for (int k = 0; k < n && !any; k++) any = couples[k] != 0;
                if (!any) continue;
                int i0 = c * Cloth.Chunk, i1 = M.Min(i0 + Cloth.Chunk, j.Length);
                for (int i = i0; i < i1; i++)
                {
                    float wi = j.W[i];
                    if (!(wi > 0f)) continue;
                    float r = j.Radius[i];
                    var x = new V3(j.PosX[i], j.PosY[i], j.PosZ[i]);
                    var prev = new V3(j.PrevX[i], j.PrevY[i], j.PrevZ[i]);
                    bool moved = false;
                    for (int k = 0; k < n; k++)
                    {
                        if (couples[k] == 0) continue;
                        ref var cd = ref cand[k];
                        ref var b = ref j.Bodies[couples[k] - 1];
                        var q = b.Start + M.Conjugate(b.Rot) * (x - b.Com);
                        if (q.x + r < cd.Bounds.min.x || q.x - r > cd.Bounds.max.x || q.y + r < cd.Bounds.min.y || q.y - r > cd.Bounds.max.y || q.z + r < cd.Bounds.min.z || q.z - r > cd.Bounds.max.z) continue;
                        if (!Contact(world.Shapes, cd, q, r, one, out float d, out var local)) continue;
                        var nrm = b.Rot * local;
                        var arm = x - nrm * (r + d) - b.Com;
                        float den = wi + BodyInv(b, arm, nrm);
                        if (!(den > 0f)) continue;
                        float lambda = -d / den;
                        x += nrm * (lambda * wi);
                        BodyApply(ref b, arm, nrm * -lambda, j.InvH);
                        var bd = b.Com - b.PrevCom + M.Cross(M.AngularDelta(b.PrevRot, b.Rot), arm);
                        var rel = x - prev - bd;
                        var tan = rel - nrm * M.Dot(rel, nrm);
                        float lt2 = M.LengthSq(tan);
                        moved = true;
                        if (!(lt2 > 1e-18f)) continue;
                        float lt = MathF.Sqrt(lt2);
                        float lim = mu * -d;
                        float slide = lt < lim ? lt : lim;
                        var t = tan * (1f / lt);
                        float tden = wi + BodyInv(b, arm, t);
                        float mag = slide / tden;
                        x -= t * (mag * wi);
                        BodyApply(ref b, arm, t * mag, j.InvH);
                    }
                    if (!moved) continue;
                    j.PosX[i] = x.x;
                    j.PosY[i] = x.y;
                    j.PosZ[i] = x.z;
                }
            }
        }

        static bool SweepParticle(in ShapeStore store, ClothCandidate* cand, int* couples, int n, V3 prev, float r, bool oneSided, ref V3 x)
        {
            var delta = x - prev;
            if (!(M.LengthSq(delta) > r * r)) return false;
            var lo = M.Min(prev, x) - new V3(r);
            var hi = M.Max(prev, x) + new V3(r);
            float best = 1f;
            var normal = default(V3);
            bool hit = false;
            for (int k = 0; k < n; k++)
            {
                if (couples != null && couples[k] != 0) continue;
                ref var cd = ref cand[k];
                if (hi.x < cd.Bounds.min.x || lo.x > cd.Bounds.max.x || hi.y < cd.Bounds.min.y || lo.y > cd.Bounds.max.y || hi.z < cd.Bounds.min.z || lo.z > cd.Bounds.max.z) continue;
                if (!Sweep(store, cd, prev, delta, r, oneSided, best, out float f, out var nrm)) continue;
                if (hit ? !(f < best) : !(f <= best)) continue;
                if (!(M.Dot(delta, nrm) < 0f)) continue;
                best = f;
                normal = nrm;
                hit = true;
            }
            if (!hit) return false;
            var at = prev + delta * best;
            var rest = x - at;
            float into = M.Dot(rest, normal);
            if (into < 0f) rest -= normal * into;
            x = at + rest;
            return true;
        }

        public static bool Sweep(in ShapeStore store, in ClothCandidate cd, V3 from, V3 delta, float r, bool oneSided, float maxFraction, out float fraction, out V3 normal)
        {
            if (cd.IsConvex != 0) return Narrow.CastConvex(Convex.Point(from, r), delta, cd.Shape, maxFraction, out fraction, out _, out normal);
            var lp = cd.Pose.InverseApply(from);
            var ld = cd.Pose.InverseRotate(delta);
            var v = new SweepLeaf { Store = store, Moving = Convex.Point(lp, r), Translation = ld, Best = maxFraction, OneSided = oneSided };
            ShapeTraverse.Sweep(store, store.Shapes.Ptr[cd.ShapeId], lp, ld, new V3(r), maxFraction, ref v);
            fraction = v.Best;
            normal = cd.Pose.Rotate(v.Normal);
            return v.Hit;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Behind(in Convex leaf, V3 p) => leaf.Type == ShapeType.Triangle && M.Dot(p - leaf.P0, M.Cross(leaf.P1 - leaf.P0, leaf.P2 - leaf.P0)) < 0f;

        [SkipLocalsInit]
        struct SweepLeaf : ILeafVisitor
        {
            public ShapeStore Store;
            public Convex Moving;
            public V3 Translation;
            public float Best;
            public V3 Normal;
            public int SubKey;
            public bool Hit;
            public bool OneSided;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (OneSided && Behind(leaf, Moving.P0)) return true;
                Take(leaf, subKey, ref maxFraction);
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var s = ref Store.Shapes.Ptr[childShape];
                if (s.IsConvex) Take(Convex.FromShape(Store, s, childPose), subKey, ref maxFraction);
                return true;
            }

            void Take(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (!Narrow.CastConvex(Moving, Translation, leaf, maxFraction, out float f, out _, out var n)) return;
                if (Hit && (f > Best || (f == Best && subKey >= SubKey))) return;
                Best = f;
                Normal = n;
                SubKey = subKey;
                Hit = true;
                maxFraction = f;
            }
        }
    }
}
