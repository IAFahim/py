using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct BulletPath
    {
        public int Body;
        public V3 Com0;
        public V3 Com1;
        public Q Rot0;
        public V3 Turn;
    }

    [Serializable]
    public struct BulletHit
    {
        public int Body;
        public int Target;
        public float Fraction;
        public Pose Pose;
    }

    public unsafe struct BulletScene
    {
        public Body* Bodies;
        public Motion* Motions;
        public Material* Materials;
        public Aabb* Bounds;
        public ShapeStore Shapes;
        public Bvh StaticTree;
        public Bvh DynamicTree;
        public V3 Grow;
        public float Slop;
    }

    public unsafe struct BulletJob
    {
        public BulletScene Scene;
        public BulletPath* Paths;
        public BulletHit* Hits;
        public int Count;
    }

    [SkipLocalsInit]
    public static unsafe class Bullets
    {
        public const float DefaultSlop = 0.005f;
        public const int MaxSegments = 16;
        public const int MaxAdvance = 32;
        public const int ChunkSize = 8;

        public static int Count(Body* bodies, int count)
        {
            int n = 0;
            for (int i = 0; i < count; i++)
                if ((bodies[i].Flags & (BodyFlags.Alive | BodyFlags.Bullet)) == (BodyFlags.Alive | BodyFlags.Bullet)) n++;
            return n;
        }

        public static int Gather(Body* bodies, SolverBody* solver, BodyState* states, int start, int end, ref Buf<BulletPath> paths)
        {
            int n = 0;
            for (int i = start; i < end; i++)
            {
                ref var s = ref solver[i];
                if (s.Moves == 0 || (bodies[s.Body].Flags & (BodyFlags.Bullet | BodyFlags.Kinematic)) != BodyFlags.Bullet) continue;
                ref var st = ref states[i];
                paths.Add(new BulletPath { Body = s.Body, Com0 = s.Com - st.Dp, Com1 = s.Com, Rot0 = s.Rot0, Turn = st.Th });
                n++;
            }
            return n;
        }

        public static V3 Grow(Body* bodies, Shape* shapes, Aabb* bounds, SolverBody* solver, int start, int end)
        {
            var g = default(V3);
            for (int i = start; i < end; i++)
            {
                ref var s = ref solver[i];
                if (s.Moves == 0) continue;
                ref var b = ref bodies[s.Body];
                if ((b.Flags & (BodyFlags.Bullet | BodyFlags.Kinematic)) == BodyFlags.Bullet) continue;
                var e = Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds);
                var o = bounds[s.Body];
                g = M.Max(g, M.Max(o.min - e.min, e.max - o.max));
            }
            return g;
        }

        public static void Apply(Body* bodies, BulletHit* hits, int count)
        {
            for (int i = 0; i < count; i++)
                if (hits[i].Target >= 0) bodies[hits[i].Body].Pose = hits[i].Pose;
        }

        public static int Chunks(int count) => (count + ChunkSize - 1) / ChunkSize;

        public static int SweepChunk(in BulletJob job, int chunk)
        {
            int start = chunk * ChunkSize;
            int end = start + ChunkSize < job.Count ? start + ChunkSize : job.Count;
            return Sweep(job.Scene, job.Paths, start, end, job.Hits);
        }

        public static int Sweep(in BulletScene scene, BulletPath* paths, int start, int end, BulletHit* hits)
        {
            int n = 0;
            for (int i = start; i < end; i++)
                if (SweepOne(scene, paths[i], out hits[i])) n++;
            return n;
        }

        static float Thinnest(in ShapeStore store, in Shape shape)
        {
            if (shape.IsConvex)
            {
                var e = shape.LocalBounds.Extents;
                return 0.5f * M.Min(e.x, M.Min(e.y, e.z));
            }
            if (shape.Type != ShapeType.Compound) return 0f;
            float half = float.MaxValue;
            var children = store.Children.Ptr + shape.Data2;
            for (int i = 0; i < shape.Count2; i++)
            {
                ref var cs = ref store.Shapes.Ptr[children[i].Shape];
                if (!cs.IsConvex) continue;
                var e = cs.LocalBounds.Extents;
                half = M.Min(half, 0.5f * M.Min(e.x, M.Min(e.y, e.z)));
            }
            return half == float.MaxValue ? 0f : half;
        }

        public static bool SweepOne(in BulletScene scene, in BulletPath path, out BulletHit hit)
        {
            hit.Body = path.Body;
            hit.Target = -1;
            hit.Fraction = 1f;
            ref var b = ref scene.Bodies[path.Body];
            hit.Pose = b.Pose;
            ref var shape = ref scene.Shapes.Shapes.Ptr[b.Shape];
            float half = Thinnest(scene.Shapes, shape);
            if (half <= 0f) return false;
            var c = scene.Motions[path.Body].CenterOfMass.pos;
            var lb = shape.LocalBounds;
            var e = lb.Extents;
            float reach = M.Length(M.Abs(lb.Center - c) + e * 0.5f);
            var delta = path.Com1 - path.Com0;
            float dist = M.Length(delta);
            float angle = M.Length(path.Turn);
            float turn = shape.Type == ShapeType.Sphere ? 0f : angle * reach;
            if (dist + turn <= 0.5f * half) return false;
            float tol = M.Max(0.5f * half, 1e-3f);
            int segs = turn > tol ? (int)M.Min(MaxSegments, turn / tol + 1f) : 1;
            var v = new Targets
            {
                Bodies = scene.Bodies,
                Materials = scene.Materials,
                Bounds = scene.Bounds,
                Store = scene.Shapes,
                Self = path.Body,
                Shape = b.Shape,
                Filter = b.Filter,
                Mode = b.Mode,
                Response = scene.Materials[b.Material].Response,
                Com0 = path.Com0,
                Com1 = path.Com1,
                Delta = delta,
                Rot0 = path.Rot0,
                Axis = angle > 0f ? path.Turn * (1f / angle) : V3.Up,
                Angle = angle,
                Local = c,
                Segments = segs,
                Slop = scene.Slop,
                Rate = dist + turn,
                Inflate = new V3(reach),
                Best = 1f,
                Target = -1
            };
            if (dist <= 0.5f * half)
            {
                var box = new Aabb(M.Min(path.Com0, path.Com1) - v.Inflate, M.Max(path.Com0, path.Com1) + v.Inflate);
                scene.StaticTree.OverlapPruned(box, ref v);
                v.Moving = true;
                scene.DynamicTree.Overlap(new Aabb(box.min - scene.Grow, box.max + scene.Grow), ref v);
                if (v.Target < 0) return false;
                var r = v.RotationAt(v.Best);
                hit.Target = v.Target;
                hit.Fraction = v.Best;
                hit.Pose = new Pose(r, path.Com0 + delta * v.Best - r * c);
                return true;
            }
            v.InvDelta = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            v.Above = Aabb.RayAbove(path.Com0, v.InvDelta);
            v.Below = Aabb.RayBelow(path.Com0, v.InvDelta);
            scene.StaticTree.SweepPruned(path.Com0, delta, v.Inflate, 1f, ref v);
            v.Moving = true;
            scene.DynamicTree.Sweep(path.Com0, delta, v.Inflate + scene.Grow, v.Best, ref v);
            if (v.Target < 0) return false;
            float inv = 1f / segs;
            float back = M.Max(v.Best - scene.Slop / dist, v.Segment * inv);
            var rot = v.RotationAt(v.Segment * inv);
            var com = path.Com0 + delta * back;
            hit.Target = v.Target;
            hit.Fraction = back;
            hit.Pose = new Pose(rot, com - rot * c);
            return true;
        }

        [SkipLocalsInit]
        struct Targets : ISweepVisitor, IBodyCollector
        {
            public Body* Bodies;
            public Material* Materials;
            public Aabb* Bounds;
            public ShapeStore Store;
            public int Self;
            public int Shape;
            public Filter Filter;
            public uint Mode;
            public CollisionResponse Response;
            public V3 Com0;
            public V3 Com1;
            public V3 Delta;
            public V3 InvDelta;
            public V3 Above;
            public V3 Below;
            public V3 Inflate;
            public Q Rot0;
            public V3 Axis;
            public float Angle;
            public V3 Local;
            public int Segments;
            public float Slop;
            public float Rate;
            public float Best;
            public int Target;
            public int Segment;
            public bool Moving;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public readonly Q RotationAt(float t) => t <= 0f ? Rot0 : M.Normalize(M.AxisAngle(Axis, Angle * t) * Rot0);

            readonly bool Skip(int body)
            {
                if (body == Self) return true;
                ref var t = ref Bodies[body];
                if (!t.IsAlive || ((t.Mode | Mode) & Modes.NoCollide) != 0 || !Filter.IsEnabled(Filter, t.Filter)) return true;
                if (Moving && (t.Flags & (BodyFlags.Bullet | BodyFlags.Kinematic)) == BodyFlags.Bullet) return true;
                var r = Materials[t.Material].Response;
                return r == CollisionResponse.None || r == CollisionResponse.RaiseTriggerEvents || Response == CollisionResponse.None || Response == CollisionResponse.RaiseTriggerEvents;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            readonly Aabb BoundsOf(int body)
            {
                if (!Moving) return Bounds[body];
                ref var t = ref Bodies[body];
                return Aabb.Transform(t.Pose, Store.Shapes.Ptr[t.Shape].LocalBounds);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            void Keep(int body, float toi, int seg)
            {
                if (toi < Best || (toi == Best && body < Target))
                {
                    Best = toi;
                    Target = body;
                    Segment = seg;
                }
            }

            public bool Visit(int body, ref float maxFraction)
            {
                if (Skip(body)) return true;
                ref var t = ref Bodies[body];
                float max = M.Min(maxFraction, Best);
                var bb = BoundsOf(body);
                if (!new Aabb(bb.min - Inflate, bb.max + Inflate).RayHit(Above, Below, InvDelta, max, out float enter)) return true;
                if (!Narrow.RayShape(Store, t.Shape, t.Pose, Com0, Delta, 1f, out _, out _, out _)) return true;
                if (!Impact(t.Shape, t.Pose, enter, max, out float toi, out int seg)) return true;
                Keep(body, toi, seg);
                maxFraction = Best;
                return true;
            }

            public bool Add(int body)
            {
                if (Skip(body)) return true;
                ref var t = ref Bodies[body];
                var bb = BoundsOf(body);
                var lo = M.Min(Com0, Com1) - Inflate;
                var hi = M.Max(Com0, Com1) + Inflate;
                if (bb.min.x > hi.x || bb.min.y > hi.y || bb.min.z > hi.z || bb.max.x < lo.x || bb.max.y < lo.y || bb.max.z < lo.z) return true;
                if (Advance(t.Shape, t.Pose, Best, out float toi)) Keep(body, toi, 0);
                return true;
            }

            bool Advance(int targetShape, in Pose targetPose, float max, out float toi)
            {
                toi = 1f;
                float t = 0f;
                for (int it = 0; it < MaxAdvance; it++)
                {
                    var rot = RotationAt(t);
                    var pose = new Pose(rot, Com0 + Delta * t - rot * Local);
                    if (!Distance(pose, targetShape, targetPose, Rate * (max - t) + Slop, out float d)) return false;
                    if (d <= Slop)
                    {
                        if (it == 0) return false;
                        toi = t;
                        return true;
                    }
                    t += (d - 0.5f * Slop) / Rate;
                    if (t > max) return false;
                }
                return false;
            }

            readonly bool Distance(in Pose pose, int targetShape, in Pose targetPose, float limit, out float distance)
            {
                ref var cs = ref Store.Shapes.Ptr[Shape];
                if (cs.IsConvex) return Narrow.DistanceShape(Store, Shape, pose, targetShape, targetPose, limit, out distance, out _, out _, out _);
                bool any = false;
                distance = limit;
                var children = Store.Children.Ptr + cs.Data2;
                for (int i = 0; i < cs.Count2; i++)
                {
                    int child = children[i].Shape;
                    if (!Store.Shapes.Ptr[child].IsConvex) continue;
                    if (!Narrow.DistanceShape(Store, child, pose * children[i].Local, targetShape, targetPose, distance, out float d, out _, out _, out _)) continue;
                    if (any && d >= distance) continue;
                    distance = d;
                    any = true;
                }
                return any;
            }

            bool Impact(int targetShape, in Pose targetPose, float enter, float max, out float toi, out int seg)
            {
                float inv = 1f / Segments;
                var step = Delta * inv;
                ref var ts = ref Store.Shapes.Ptr[targetShape];
                int first = enter > 1e-4f ? (int)M.Min(Segments - 1, (enter - 1e-4f) * Segments) : 0;
                for (int k = first; k < Segments; k++)
                {
                    float t0 = k * inv;
                    if (t0 > max) break;
                    var rot = RotationAt(t0);
                    var com = Com0 + Delta * t0;
                    var pose = new Pose(rot, com - rot * Local);
                    float local = M.Min(1f, (max - t0) * Segments);
                    if (!CastPieces(pose, step, Com1 - com, ts, targetPose, k == 0, local, out float f)) continue;
                    if (f <= 0f)
                    {
                        toi = t0;
                        seg = k - 1;
                    }
                    else
                    {
                        toi = t0 + f * inv;
                        seg = k;
                    }
                    return toi <= max;
                }
                toi = 1f;
                seg = 0;
                return false;
            }

            readonly bool CastPieces(in Pose pose, in V3 step, in V3 rest, in Shape target, in Pose targetPose, bool first, float local, out float fraction)
            {
                ref var cs = ref Store.Shapes.Ptr[Shape];
                if (cs.IsConvex) return Cast(Store, cs, pose, step, rest, target, targetPose, first, Slop, local, out fraction);
                bool any = false;
                fraction = local;
                var children = Store.Children.Ptr + cs.Data2;
                for (int i = 0; i < cs.Count2; i++)
                {
                    ref var child = ref Store.Shapes.Ptr[children[i].Shape];
                    if (!child.IsConvex) continue;
                    if (!Cast(Store, child, pose * children[i].Local, step, rest, target, targetPose, first, Slop, fraction, out float f)) continue;
                    if (any && f >= fraction) continue;
                    fraction = f;
                    any = true;
                }
                return any;
            }
        }

        public static bool Cast(in ShapeStore store, in Shape cast, in Pose start, in V3 translation, in V3 rest, in Shape target, in Pose targetPose, bool ignoreStart, float slop, float maxFraction, out float fraction)
        {
            if (target.IsConvex)
            {
                var mc = Convex.FromShape(store, cast, start);
                var tc = Convex.FromShape(store, target, targetPose);
                if (!Narrow.CastConvex(mc, translation, tc, maxFraction, out fraction, out _, out var n)) return false;
                return Accept(fraction, n, translation, rest, ignoreStart, slop);
            }
            var rel = targetPose.Inverse() * start;
            var bb = Aabb.Transform(rel, cast.LocalBounds);
            var v = new Leaves
            {
                Store = store,
                Moving = Convex.FromShape(store, cast, rel),
                Translation = targetPose.InverseRotate(translation),
                Rest = targetPose.InverseRotate(rest),
                IgnoreStart = ignoreStart,
                Slop = slop,
                Best = maxFraction
            };
            ShapeTraverse.Sweep(store, target, bb.Center, v.Translation, bb.Extents * 0.5f, maxFraction, ref v);
            fraction = v.Best;
            return v.Hit;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Accept(float f, in V3 n, in V3 translation, in V3 rest, bool ignoreStart, float slop) => f > 0f ? -M.Dot(rest - translation * f, n) > slop : !ignoreStart;

        [SkipLocalsInit]
        struct Leaves : ILeafVisitor
        {
            public ShapeStore Store;
            public Convex Moving;
            public V3 Translation;
            public V3 Rest;
            public bool IgnoreStart;
            public float Slop;
            public float Best;
            public bool Hit;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                Try(leaf, ref maxFraction);
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var s = ref Store.Shapes.Ptr[childShape];
                if (s.IsConvex) Try(Convex.FromShape(Store, s, childPose), ref maxFraction);
                return true;
            }

            void Try(in Convex leaf, ref float maxFraction)
            {
                if (!Narrow.CastConvex(Moving, Translation, leaf, M.Min(maxFraction, Best), out float f, out _, out var n)) return;
                if (!Accept(f, n, Translation, Rest, IgnoreStart, Slop)) return;
                if (Hit && f >= Best) return;
                Best = f;
                Hit = true;
                maxFraction = f;
            }
        }
    }
}
