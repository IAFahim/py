using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
#endif

namespace Py
{
    [Serializable]
    public struct ProjectileDesc
    {
        public V3 Position;
        public V3 Velocity;
        public float Radius;
        public float GravityFactor;
        public float LinearDrag;
        public float QuadraticDrag;
        public float Restitution;
        public float Mass;
        public Filter Filter;
        public int IgnoreBody;
        public int LifetimeTicks;
        public int Bounces;
        public ulong User;

        public ProjectileDesc(V3 position, V3 velocity, Filter filter, int ignoreBody = -1, int lifetimeTicks = 0)
        {
            Position = position;
            Velocity = velocity;
            Radius = 0f;
            GravityFactor = 1f;
            LinearDrag = 0f;
            QuadraticDrag = 0f;
            Restitution = 0f;
            Mass = 0f;
            Filter = filter;
            IgnoreBody = ignoreBody;
            LifetimeTicks = lifetimeTicks;
            Bounces = 0;
            User = 0;
        }
    }

    [Serializable]
    public struct ProjectileHit
    {
        public int Projectile;
        public int Body;
        public int SubKey;
        public ushort Material;
        public byte Bounce;
        public byte Killed;
        public V3 Position;
        public V3 Normal;
        public V3 Velocity;
        public float Fraction;
        public float Time;
        public float Mass;
        public ulong User;
    }

    public unsafe struct ProjectileJob
    {
        public float* PosX;
        public float* PosY;
        public float* PosZ;
        public float* VelX;
        public float* VelY;
        public float* VelZ;
        public float* GravityFactor;
        public float* LinearDrag;
        public float* QuadraticDrag;
        public float* Radius;
        public float* Restitution;
        public float* Mass;
        public Filter* Filter;
        public int* Ignore;
        public int* TicksLeft;
        public int* Bounces;
        public ulong* User;
        public byte* State;
        public V3 Gravity;
        public float Dt;
    }

    public unsafe struct Projectiles : IDisposable
    {
        public const int MaxHitsPerTick = ProjectileKernels.Passes;
        const uint SnapshotMagic = 0x4A525050u;

        struct Header
        {
            public uint Magic;
            public int Length;
            public int Alive;
            public int Reserved;
        }

        public AlignedBuf<float> PosX;
        public AlignedBuf<float> PosY;
        public AlignedBuf<float> PosZ;
        public AlignedBuf<float> VelX;
        public AlignedBuf<float> VelY;
        public AlignedBuf<float> VelZ;
        public AlignedBuf<float> GravityFactor;
        public AlignedBuf<float> LinearDrag;
        public AlignedBuf<float> QuadraticDrag;
        public AlignedBuf<float> Radius;
        public AlignedBuf<float> Restitution;
        public AlignedBuf<float> Mass;
        public AlignedBuf<Filter> Filter;
        public AlignedBuf<int> Ignore;
        public AlignedBuf<int> TicksLeft;
        public AlignedBuf<int> Bounces;
        public AlignedBuf<ulong> User;
        public AlignedBuf<byte> State;
        Buf<int> freeList;
        int length;
        int alive;

        public static Projectiles Create(int capacity = 1024)
        {
            var p = default(Projectiles);
            capacity = capacity < 64 ? 64 : (capacity + 63) & ~63;
            p.freeList = new Buf<int>(16);
            p.Size(capacity);
            p.Size(0);
            return p;
        }

        public readonly int Length => length;

        public readonly int Count => alive;

        public readonly bool IsAlive(int slot) => (uint)slot < (uint)length && State.Ptr[slot] != 0;

        public readonly V3 Position(int slot) => new V3(PosX.Ptr[slot], PosY.Ptr[slot], PosZ.Ptr[slot]);

        public readonly V3 Velocity(int slot) => new V3(VelX.Ptr[slot], VelY.Ptr[slot], VelZ.Ptr[slot]);

        void Size(int n)
        {
            PosX.Resize(n);
            PosY.Resize(n);
            PosZ.Resize(n);
            VelX.Resize(n);
            VelY.Resize(n);
            VelZ.Resize(n);
            GravityFactor.Resize(n);
            LinearDrag.Resize(n);
            QuadraticDrag.Resize(n);
            Radius.Resize(n);
            Restitution.Resize(n);
            Mass.Resize(n);
            Filter.Resize(n);
            Ignore.Resize(n);
            TicksLeft.Resize(n);
            Bounces.Resize(n);
            User.Resize(n);
            State.Resize(n);
            length = n;
        }

        public int Spawn(in ProjectileDesc d)
        {
            int id;
            if (freeList.Length > 0) id = freeList.Ptr[--freeList.Length];
            else
            {
                id = length;
                Size(length + 1);
            }
            PosX.Ptr[id] = d.Position.x;
            PosY.Ptr[id] = d.Position.y;
            PosZ.Ptr[id] = d.Position.z;
            VelX.Ptr[id] = d.Velocity.x;
            VelY.Ptr[id] = d.Velocity.y;
            VelZ.Ptr[id] = d.Velocity.z;
            GravityFactor.Ptr[id] = d.GravityFactor;
            LinearDrag.Ptr[id] = d.LinearDrag;
            QuadraticDrag.Ptr[id] = d.QuadraticDrag;
            Radius.Ptr[id] = d.Radius;
            Restitution.Ptr[id] = d.Restitution;
            Mass.Ptr[id] = d.Mass;
            Filter.Ptr[id] = d.Filter;
            Ignore.Ptr[id] = d.IgnoreBody;
            TicksLeft.Ptr[id] = d.LifetimeTicks < 0 ? 0 : d.LifetimeTicks;
            Bounces.Ptr[id] = d.Bounces < 0 ? 0 : d.Bounces;
            User.Ptr[id] = d.User;
            State.Ptr[id] = 1;
            alive++;
            return id;
        }

        public void Kill(int slot)
        {
            if (!IsAlive(slot)) return;
            var job = Job(default, 0f);
            ProjectileKernels.Clear(job, slot);
            alive--;
            freeList.Add(slot);
            for (int i = freeList.Length - 1; i > 0 && freeList.Ptr[i] > freeList.Ptr[i - 1]; i--)
                (freeList.Ptr[i], freeList.Ptr[i - 1]) = (freeList.Ptr[i - 1], freeList.Ptr[i]);
        }

        public void Clear()
        {
            for (int i = 0; i < length; i++)
                if (State.Ptr[i] != 0) ProjectileKernels.Clear(Job(default, 0f), i);
            Size(0);
            freeList.Clear();
            alive = 0;
        }

        public readonly ProjectileJob Job(V3 gravity, float dt) => new ProjectileJob
        {
            PosX = PosX.Ptr,
            PosY = PosY.Ptr,
            PosZ = PosZ.Ptr,
            VelX = VelX.Ptr,
            VelY = VelY.Ptr,
            VelZ = VelZ.Ptr,
            GravityFactor = GravityFactor.Ptr,
            LinearDrag = LinearDrag.Ptr,
            QuadraticDrag = QuadraticDrag.Ptr,
            Radius = Radius.Ptr,
            Restitution = Restitution.Ptr,
            Mass = Mass.Ptr,
            Filter = Filter.Ptr,
            Ignore = Ignore.Ptr,
            TicksLeft = TicksLeft.Ptr,
            Bounces = Bounces.Ptr,
            User = User.Ptr,
            State = State.Ptr,
            Gravity = gravity,
            Dt = dt
        };

        public void Step(in World world, float dt, ref Buf<ProjectileHit> hits)
        {
            hits.Clear();
            if (length == 0) return;
            hits.Reserve(length * MaxHitsPerTick);
            var job = Job(world.Gravity, dt);
            hits.Length = ProjectileKernels.StepRange(job, world, 0, length, hits.Ptr, out int killed);
            Finish(killed);
        }

        public void Finish(int killed)
        {
            if (killed <= 0) return;
            alive -= killed;
            while (length > 0 && State.Ptr[length - 1] == 0) length--;
            Size(length);
            freeList.Clear();
            for (int i = length - 1; i >= 0; i--)
                if (State.Ptr[i] == 0) freeList.Add(i);
        }

        public static void ApplyImpacts(ref World world, in Buf<ProjectileHit> hits, float impulseScale)
        {
            for (int i = 0; i < hits.Length; i++)
                if (ProjectileKernels.Impact(world, hits.Ptr[i], impulseScale, out var push)) world.AddPush(push);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long Pad(long bytes) => (bytes + 63) & ~63L;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Segment(World.SnapshotLayout* l, ref int k, void* p, long bytes)
        {
            l->Ptr[k] = (long)p;
            l->Bytes[k] = bytes;
            l->Offset[k] = l->Total;
            l->Total += Pad(bytes);
            k++;
        }

        readonly void Layout(World.SnapshotLayout* l, Header* h, int n)
        {
            l->Total = 0;
            int k = 0;
            Segment(l, ref k, h, sizeof(Header));
            Segment(l, ref k, PosX.Ptr, n * 4L);
            Segment(l, ref k, PosY.Ptr, n * 4L);
            Segment(l, ref k, PosZ.Ptr, n * 4L);
            Segment(l, ref k, VelX.Ptr, n * 4L);
            Segment(l, ref k, VelY.Ptr, n * 4L);
            Segment(l, ref k, VelZ.Ptr, n * 4L);
            Segment(l, ref k, GravityFactor.Ptr, n * 4L);
            Segment(l, ref k, LinearDrag.Ptr, n * 4L);
            Segment(l, ref k, QuadraticDrag.Ptr, n * 4L);
            Segment(l, ref k, Radius.Ptr, n * 4L);
            Segment(l, ref k, Restitution.Ptr, n * 4L);
            Segment(l, ref k, Mass.Ptr, n * 4L);
            Segment(l, ref k, Filter.Ptr, (long)n * sizeof(Filter));
            Segment(l, ref k, Ignore.Ptr, n * 4L);
            Segment(l, ref k, TicksLeft.Ptr, n * 4L);
            Segment(l, ref k, Bounces.Ptr, n * 4L);
            Segment(l, ref k, User.Ptr, n * 8L);
            Segment(l, ref k, State.Ptr, n);
            for (; k < World.SnapshotLayout.Segments; k++)
            {
                l->Ptr[k] = 0;
                l->Bytes[k] = 0;
                l->Offset[k] = l->Total;
            }
        }

        readonly Header Head() => new Header { Magic = SnapshotMagic, Length = length, Alive = alive };

        public readonly int SnapshotSize
        {
            get
            {
                long n = length;
                return (int)(Pad(sizeof(Header)) + 15 * Pad(n * 4) + Pad(n * sizeof(Filter)) + Pad(n * 8) + Pad(n));
            }
        }

        [SkipLocalsInit]
        public readonly void Capture(byte* dst)
        {
            var h = Head();
            World.SnapshotLayout l;
            Layout(&l, &h, length);
            World.CaptureRange(&l, dst, 0, l.Total);
        }

        [SkipLocalsInit]
        public readonly ulong Digest()
        {
            var h = Head();
            World.SnapshotLayout l;
            Layout(&l, &h, length);
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            World.HashRange(&l, 0, l.Total >> 6, acc);
            return PyHash.Finish(acc, l.Total);
        }

        [SkipLocalsInit]
        public void Restore(byte* src)
        {
            var src0 = *(Header*)src;
            Size(src0.Length);
            var h = default(Header);
            World.SnapshotLayout l;
            Layout(&l, &h, src0.Length);
            World.RestoreRange(&l, src, 0, l.Total);
            alive = src0.Alive;
            freeList.Clear();
            for (int i = length - 1; i >= 0; i--)
                if (State.Ptr[i] == 0) freeList.Add(i);
        }

        public void Dispose()
        {
            PosX.Dispose();
            PosY.Dispose();
            PosZ.Dispose();
            VelX.Dispose();
            VelY.Dispose();
            VelZ.Dispose();
            GravityFactor.Dispose();
            LinearDrag.Dispose();
            QuadraticDrag.Dispose();
            Radius.Dispose();
            Restitution.Dispose();
            Mass.Dispose();
            Filter.Dispose();
            Ignore.Dispose();
            TicksLeft.Dispose();
            Bounces.Dispose();
            User.Dispose();
            State.Dispose();
            freeList.Dispose();
            length = 0;
            alive = 0;
        }
    }

    public static unsafe class ProjectileKernels
    {
        public const int Passes = 4;
        public const int Chunk = 64;
        public const float Skin = 1e-3f;

        struct Lane
        {
            public V3 Start;
            public V3 End;
            public V3 Velocity;
            public float T0;
            public int Slot;
            public int Index;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Clear(in ProjectileJob j, int i)
        {
            j.PosX[i] = 0f;
            j.PosY[i] = 0f;
            j.PosZ[i] = 0f;
            j.VelX[i] = 0f;
            j.VelY[i] = 0f;
            j.VelZ[i] = 0f;
            j.GravityFactor[i] = 0f;
            j.LinearDrag[i] = 0f;
            j.QuadraticDrag[i] = 0f;
            j.Radius[i] = 0f;
            j.Restitution[i] = 0f;
            j.Mass[i] = 0f;
            j.Filter[i] = default;
            j.Ignore[i] = 0;
            j.TicksLeft[i] = 0;
            j.Bounces[i] = 0;
            j.User[i] = 0;
            j.State[i] = 0;
        }

        [SkipLocalsInit]
        public static void IntegrateScalar(float* px, float* py, float* pz, float* vx, float* vy, float* vz, float* gravity, float* linear, float* quadratic, float* nx, float* ny, float* nz, V3 g, float dt, int count)
        {
            float gx = g.x * dt, gy = g.y * dt, gz = g.z * dt;
            for (int i = 0; i < count; i++) One(px, py, pz, vx, vy, vz, gravity, linear, quadratic, nx, ny, nz, gx, gy, gz, dt, i);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void One(float* px, float* py, float* pz, float* vx, float* vy, float* vz, float* gravity, float* linear, float* quadratic, float* nx, float* ny, float* nz, float gx, float gy, float gz, float dt, int i)
        {
            float f = gravity[i];
            float ax = vx[i] + gx * f, ay = vy[i] + gy * f, az = vz[i] + gz * f;
            float s = MathF.Sqrt(ax * ax + ay * ay + az * az);
            float inv = 1f / (1f + dt * (linear[i] + quadratic[i] * s));
            ax *= inv;
            ay *= inv;
            az *= inv;
            vx[i] = ax;
            vy[i] = ay;
            vz[i] = az;
            nx[i] = px[i] + ax * dt;
            ny[i] = py[i] + ay * dt;
            nz[i] = pz[i] + az * dt;
        }

        [SkipLocalsInit]
        public static void Integrate(float* px, float* py, float* pz, float* vx, float* vy, float* vz, float* gravity, float* linear, float* quadratic, float* nx, float* ny, float* nz, V3 g, float dt, int count)
        {
            float gx = g.x * dt, gy = g.y * dt, gz = g.z * dt;
            int i = 0;
#if NET
            if (Vector256.IsHardwareAccelerated)
            {
                var vgx = Vector256.Create(gx);
                var vgy = Vector256.Create(gy);
                var vgz = Vector256.Create(gz);
                var vdt = Vector256.Create(dt);
                var one = Vector256.Create(1f);
                for (; i + 8 <= count; i += 8)
                {
                    var f = Vector256.Load(gravity + i);
                    var ax = Vector256.Load(vx + i) + vgx * f;
                    var ay = Vector256.Load(vy + i) + vgy * f;
                    var az = Vector256.Load(vz + i) + vgz * f;
                    var s = Vector256.Sqrt(ax * ax + ay * ay + az * az);
                    var inv = one / (one + vdt * (Vector256.Load(linear + i) + Vector256.Load(quadratic + i) * s));
                    ax *= inv;
                    ay *= inv;
                    az *= inv;
                    ax.Store(vx + i);
                    ay.Store(vy + i);
                    az.Store(vz + i);
                    (Vector256.Load(px + i) + ax * vdt).Store(nx + i);
                    (Vector256.Load(py + i) + ay * vdt).Store(ny + i);
                    (Vector256.Load(pz + i) + az * vdt).Store(nz + i);
                }
            }
            else if (Vector128.IsHardwareAccelerated)
            {
                var vgx = Vector128.Create(gx);
                var vgy = Vector128.Create(gy);
                var vgz = Vector128.Create(gz);
                var vdt = Vector128.Create(dt);
                var one = Vector128.Create(1f);
                for (; i + 4 <= count; i += 4)
                {
                    var f = Vector128.Load(gravity + i);
                    var ax = Vector128.Load(vx + i) + vgx * f;
                    var ay = Vector128.Load(vy + i) + vgy * f;
                    var az = Vector128.Load(vz + i) + vgz * f;
                    var s = Vector128.Sqrt(ax * ax + ay * ay + az * az);
                    var inv = one / (one + vdt * (Vector128.Load(linear + i) + Vector128.Load(quadratic + i) * s));
                    ax *= inv;
                    ay *= inv;
                    az *= inv;
                    ax.Store(vx + i);
                    ay.Store(vy + i);
                    az.Store(vz + i);
                    (Vector128.Load(px + i) + ax * vdt).Store(nx + i);
                    (Vector128.Load(py + i) + ay * vdt).Store(ny + i);
                    (Vector128.Load(pz + i) + az * vdt).Store(nz + i);
                }
            }
#endif
            for (; i < count; i++) One(px, py, pz, vx, vy, vz, gravity, linear, quadratic, nx, ny, nz, gx, gy, gz, dt, i);
        }

        public static int StepRange(in ProjectileJob job, in World world, int start, int end, ProjectileHit* hits, out int killed) => StepRange(job, world, start, end, hits, out killed, true);

        [SkipLocalsInit]
        internal static int StepRange(in ProjectileJob job, in World world, int start, int end, ProjectileHit* hits, out int killed, bool batch)
        {
            float* nx = stackalloc float[Chunk];
            float* ny = stackalloc float[Chunk];
            float* nz = stackalloc float[Chunk];
            var lanes = stackalloc Lane[Chunk];
            var next = stackalloc Lane[Chunk];
            var rayIn = stackalloc RayCastInput[Chunk];
            var rayOut = stackalloc RayCastHit[Chunk];
            var rayLane = stackalloc int[Chunk];
            var balls = stackalloc Ball[Chunk];
            int* ballLane = stackalloc int[Chunk];
            bool prune = batch && world.StaticTreeCurrent;
            var laneHits = stackalloc ProjectileHit[Chunk * Passes];
            int* hitCount = stackalloc int[Chunk];
            byte* dead = stackalloc byte[Chunk];
            int written = 0;
            killed = 0;
            float dt = job.Dt;
            for (int c0 = start; c0 < end; c0 += Chunk)
            {
                int n = end - c0 < Chunk ? end - c0 : Chunk;
                Integrate(job.PosX + c0, job.PosY + c0, job.PosZ + c0, job.VelX + c0, job.VelY + c0, job.VelZ + c0, job.GravityFactor + c0, job.LinearDrag + c0, job.QuadraticDrag + c0, nx, ny, nz, job.Gravity, dt, n);
                int active = 0;
                for (int k = 0; k < n; k++)
                {
                    hitCount[k] = 0;
                    dead[k] = 0;
                    int slot = c0 + k;
                    if (job.State[slot] == 0) continue;
                    ref var ln = ref lanes[active++];
                    ln.Slot = slot;
                    ln.Index = k;
                    ln.Start = new V3(job.PosX[slot], job.PosY[slot], job.PosZ[slot]);
                    ln.End = new V3(nx[k], ny[k], nz[k]);
                    ln.Velocity = new V3(job.VelX[slot], job.VelY[slot], job.VelZ[slot]);
                    ln.T0 = 0f;
                }
                for (int pass = 0; pass < Passes && active > 0; pass++)
                {
                    int rays = 0, spheres = 0;
                    for (int a = 0; a < active; a++)
                    {
                        ref var ln = ref lanes[a];
                        var d = ln.End - ln.Start;
                        if (d.x == 0f && d.y == 0f && d.z == 0f) continue;
                        if (job.Radius[ln.Slot] != 0f)
                        {
                            ballLane[spheres++] = a;
                            continue;
                        }
                        ref var ri = ref rayIn[rays];
                        ri.Origin = ln.Start;
                        ri.Direction = d;
                        ri.MaxDistance = 1f;
                        ri.Filter = job.Filter[ln.Slot];
                        ri.IgnoreBody = job.Ignore[ln.Slot];
                        rayLane[rays++] = a;
                    }
                    if (rays > 0) world.CastRays(rayIn, rayOut, 0, rays);
                    if (spheres > 0) SphereCasts(job, world, lanes, ballLane, spheres, prune, balls);
                    int r = 0, moving = 0, sp = 0;
                    for (int a = 0; a < active; a++)
                    {
                        ref var ln = ref lanes[a];
                        int slot = ln.Slot;
                        var d = ln.End - ln.Start;
                        bool hit;
                        float f;
                        V3 point, normal;
                        int body, subKey;
                        ushort material;
                        if (r < rays && rayLane[r] == a)
                        {
                            ref var rh = ref rayOut[r++];
                            hit = rh.Body >= 0;
                            f = rh.Distance;
                            point = rh.Point;
                            normal = rh.Normal;
                            body = rh.Body;
                            subKey = rh.SubKey;
                            material = rh.Material;
                        }
                        else if (sp < spheres && ballLane[sp] == a)
                        {
                            ref var bh = ref balls[sp++];
                            if (bh.Body == Pending) hit = SphereCast(world, ln.Start, job.Radius[slot], d, job.Filter[slot], job.Ignore[slot], out f, out point, out normal, out body, out subKey, out material);
                            else
                            {
                                hit = bh.Body >= 0;
                                f = bh.Fraction;
                                point = bh.Position;
                                normal = bh.Normal;
                                body = bh.Body;
                                subKey = bh.SubKey;
                                material = bh.Material;
                            }
                        }
                        else
                        {
                            hit = false;
                            f = 1f;
                            point = default;
                            normal = default;
                            body = -1;
                            subKey = 0;
                            material = 0;
                        }
                        if (!hit)
                        {
                            job.PosX[slot] = ln.End.x;
                            job.PosY[slot] = ln.End.y;
                            job.PosZ[slot] = ln.End.z;
                            job.VelX[slot] = ln.Velocity.x;
                            job.VelY[slot] = ln.Velocity.y;
                            job.VelZ[slot] = ln.Velocity.z;
                            continue;
                        }
                        int k = ln.Index;
                        ref var h = ref laneHits[k * Passes + hitCount[k]++];
                        h.Projectile = slot;
                        h.Body = body;
                        h.SubKey = subKey;
                        h.Material = material;
                        h.Bounce = (byte)pass;
                        h.Position = point;
                        h.Normal = normal;
                        h.Velocity = ln.Velocity;
                        h.Fraction = f;
                        h.Time = ln.T0 + f * (1f - ln.T0);
                        h.Mass = job.Mass[slot];
                        h.User = job.User[slot];
                        float e = job.Restitution[slot];
                        if (job.Bounces[slot] <= 0 || !(e > 0f))
                        {
                            h.Killed = 1;
                            dead[k] = 1;
                            continue;
                        }
                        h.Killed = 0;
                        job.Bounces[slot]--;
                        var v = ln.Velocity;
                        float vn = M.Dot(v, normal);
                        if (vn < 0f) v -= normal * ((1f + e) * vn);
                        var center = ln.Start + d * f + normal * Skin;
                        float t = h.Time;
                        var stop = center + v * (dt * (1f - t));
                        if (pass == Passes - 1)
                        {
                            stop = center;
                        }
                        job.PosX[slot] = stop.x;
                        job.PosY[slot] = stop.y;
                        job.PosZ[slot] = stop.z;
                        job.VelX[slot] = v.x;
                        job.VelY[slot] = v.y;
                        job.VelZ[slot] = v.z;
                        if (pass == Passes - 1) continue;
                        ref var nl = ref next[moving++];
                        nl.Slot = slot;
                        nl.Index = k;
                        nl.Start = center;
                        nl.End = stop;
                        nl.Velocity = v;
                        nl.T0 = t;
                    }
                    var swap = lanes;
                    lanes = next;
                    next = swap;
                    active = moving;
                }
                for (int k = 0; k < n; k++)
                {
                    int slot = c0 + k;
                    int c = hitCount[k];
                    for (int q = 0; q < c; q++) hits[written++] = laneHits[k * Passes + q];
                    if (job.State[slot] == 0) continue;
                    if (dead[k] == 0)
                    {
                        int left = job.TicksLeft[slot];
                        if (left <= 0 || --job.TicksLeft[slot] > 0) continue;
                    }
                    Clear(job, slot);
                    killed++;
                }
            }
            return written;
        }

        const int Shared = 32;
        const int Pending = int.MinValue;
        const int MinGroup = 4;
        const float Group = 4f;

        struct Ball
        {
            public V3 Position;
            public V3 Normal;
            public float Fraction;
            public int Body;
            public int SubKey;
            public ushort Material;
        }

        struct Collect : IBodyCollector
        {
            public int* Ids;
            public int Count;

            public bool Add(int body)
            {
                if (Count == Shared)
                {
                    Count = Shared + 1;
                    return false;
                }
                Ids[Count++] = body;
                return true;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Pad(V3 a, V3 b, float r) => (M.CMax(M.Abs(a)) + M.CMax(M.Abs(b)) + r + 1f) * (1f / 4096f);

        [SkipLocalsInit]
        static void SphereCasts(in ProjectileJob job, in World world, Lane* lanes, int* which, int count, bool prune, Ball* results)
        {
            int* buffer = stackalloc int[2 * Shared];
            int* shared = prune ? buffer : null;
            for (int q = 0; q < count;)
            {
                int e = q + 1, n = -1, m = -1;
                if (shared != null)
                {
                    var s0 = lanes[which[q]].Start;
                    while (e < count && M.CMax(M.Abs(lanes[which[e]].Start - s0)) <= Group) e++;
                    if (e - q >= MinGroup)
                    {
                        var lo = new V3(float.MaxValue);
                        var hi = new V3(-float.MaxValue);
                        for (int k = q; k < e; k++)
                        {
                            ref var ln = ref lanes[which[k]];
                            float r = job.Radius[ln.Slot];
                            var pad = new V3(Pad(ln.Start, ln.End, r) + r);
                            lo = M.Min(lo, M.Min(ln.Start, ln.End) - pad);
                            hi = M.Max(hi, M.Max(ln.Start, ln.End) + pad);
                        }
                        if (M.CMax(hi - lo) <= 4f * Group)
                        {
                            var box = new Aabb(lo, hi);
                            var c = new Collect { Ids = shared };
                            world.StaticTree.OverlapPruned(box, ref c);
                            if (c.Count <= Shared)
                            {
                                n = c.Count;
                                if (world.DynamicTreeCurrent)
                                {
                                    var d = new Collect { Ids = shared + Shared };
                                    world.DynamicTree.Overlap(box, ref d);
                                    if (d.Count <= Shared) m = d.Count;
                                }
                            }
                        }
                    }
                }
                for (; q < e; q++)
                {
                    ref var o = ref results[q];
                    if (n < 0)
                    {
                        o.Body = Pending;
                        continue;
                    }
                    ref var ln = ref lanes[which[q]];
                    int slot = ln.Slot;
                    Cast(world, ln.Start, job.Radius[slot], ln.End - ln.Start, job.Filter[slot], job.Ignore[slot], shared, n, m, out o.Fraction, out o.Position, out o.Normal, out o.Body, out o.SubKey, out o.Material);
                }
            }
        }

        [SkipLocalsInit]
        public static bool SphereCast(in World world, V3 center, float radius, V3 translation, in Filter filter, int ignoreBody, out float fraction, out V3 position, out V3 normal, out int body, out int subKey, out ushort material)
        {
            fixed (ShapeStore* store = &world.Shapes)
            {
                var v = default(SphereVisitor);
                v.Bodies = world.Bodies.Ptr;
                v.Bounds = world.Bounds.Ptr;
                v.Materials = world.Materials.Ptr;
                v.Store = store;
                v.Sphere.Type = ShapeType.Sphere;
                v.Sphere.Radius = radius;
                v.Sphere.Orientation = Q.Identity;
                v.Sphere.LocalBounds = new Aabb(-new V3(radius), new V3(radius));
                v.Start = new Pose(Q.Identity, center);
                v.Translation = translation;
                v.Filter = filter;
                v.Ignore = ignoreBody;
                v.Best = 1f;
                v.Body = -1;
                var bb = Aabb.Transform(v.Start, v.Sphere.LocalBounds);
                var origin = bb.Center;
                v.Inflate = bb.Extents * 0.5f;
                v.InvDelta = new V3(1f / translation.x, 1f / translation.y, 1f / translation.z);
                v.Above = Aabb.RayAbove(origin, v.InvDelta);
                v.Below = Aabb.RayBelow(origin, v.InvDelta);
                world.StaticTree.SweepPruned(origin, translation, v.Inflate, 1f, ref v);
                world.DynamicTree.Sweep(origin, translation, v.Inflate, v.Best, ref v);
                fraction = v.Best;
                position = v.Position;
                normal = v.Normal;
                body = v.Body;
                subKey = v.SubKey;
                material = v.Material;
                return v.Body >= 0;
            }
        }

        [SkipLocalsInit]
        static bool Cast(in World world, V3 center, float radius, V3 translation, in Filter filter, int ignoreBody, int* shared, int sharedCount, int movingCount, out float fraction, out V3 position, out V3 normal, out int body, out int subKey, out ushort material)
        {
            fixed (ShapeStore* store = &world.Shapes)
            {
                var v = default(SphereVisitor);
                v.Bodies = world.Bodies.Ptr;
                v.Bounds = world.Bounds.Ptr;
                v.Materials = world.Materials.Ptr;
                v.Store = store;
                v.Sphere.Type = ShapeType.Sphere;
                v.Sphere.Radius = radius;
                v.Sphere.Orientation = Q.Identity;
                v.Sphere.LocalBounds = new Aabb(-new V3(radius), new V3(radius));
                v.Start = new Pose(Q.Identity, center);
                v.Translation = translation;
                v.Filter = filter;
                v.Ignore = ignoreBody;
                v.Best = 1f;
                v.Body = -1;
                var bb = Aabb.Transform(v.Start, v.Sphere.LocalBounds);
                var origin = bb.Center;
                v.Inflate = bb.Extents * 0.5f;
                v.InvDelta = new V3(1f / translation.x, 1f / translation.y, 1f / translation.z);
                v.Above = Aabb.RayAbove(origin, v.InvDelta);
                v.Below = Aabb.RayBelow(origin, v.InvDelta);
                if (Many(shared, sharedCount, origin, translation, ref v)) world.StaticTree.SweepPruned(origin, translation, v.Inflate, 1f, ref v);
                if (movingCount < 0 || Many(shared + Shared, movingCount, origin, translation, ref v)) world.DynamicTree.Sweep(origin, translation, v.Inflate, v.Best, ref v);
                fraction = v.Best;
                position = v.Position;
                normal = v.Normal;
                body = v.Body;
                subKey = v.SubKey;
                material = v.Material;
                return v.Body >= 0;
            }
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool Many(int* shared, int count, V3 origin, V3 translation, ref SphereVisitor v)
        {
            var end = origin + translation;
            var pad = new V3(Pad(origin, end, M.CMax(v.Inflate))) + v.Inflate;
            var lo = M.Min(origin, end) - pad;
            var hi = M.Max(origin, end) + pad;
            int only = -1, live = 0;
            var bounds = v.Bounds;
            for (int k = 0; k < count; k++)
            {
                int id = shared[k];
                ref var b = ref bounds[id];
                if (b.min.x > hi.x || b.max.x < lo.x || b.min.y > hi.y || b.max.y < lo.y || b.min.z > hi.z || b.max.z < lo.z || !v.Passes(id)) continue;
                if (++live > 1) return true;
                only = id;
            }
            if (live == 1)
            {
                float max = v.Best;
                v.Visit(only, ref max);
            }
            return false;
        }

        [SkipLocalsInit]
        struct SphereVisitor : ISweepVisitor
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Material* Materials;
            public ShapeStore* Store;
            public Shape Sphere;
            public Pose Start;
            public V3 Translation;
            public V3 Inflate;
            public V3 InvDelta;
            public V3 Above;
            public V3 Below;
            public Filter Filter;
            public int Ignore;
            public float Best;
            public V3 Position;
            public V3 Normal;
            public int Body;
            public int SubKey;
            public ushort Material;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Passes(int body)
            {
                ref var b = ref Bodies[body];
                if (body == Ignore || !b.IsAlive || (b.Mode & Modes.NoQuery) != 0 || !Py.Filter.IsEnabled(Filter, b.Filter)) return false;
                var resp = Materials[b.Material].Response;
                if (resp != CollisionResponse.Collide && resp != CollisionResponse.CollideRaiseEvents) return false;
                var bb = Bounds[body];
                return new Aabb(bb.min - Inflate, bb.max + Inflate).RayHit(Above, Below, InvDelta, Best, out _);
            }

            public bool Visit(int body, ref float maxFraction)
            {
                ref var b = ref Bodies[body];
                if (body == Ignore || !b.IsAlive || (b.Mode & Modes.NoQuery) != 0 || !Py.Filter.IsEnabled(Filter, b.Filter)) return true;
                var resp = Materials[b.Material].Response;
                if (resp != CollisionResponse.Collide && resp != CollisionResponse.CollideRaiseEvents) return true;
                float max = Best;
                var bb = Bounds[body];
                if (!new Aabb(bb.min - Inflate, bb.max + Inflate).RayHit(Above, Below, InvDelta, max, out _)) return true;
                if (!Narrowphase(*Store, Sphere, Start, Translation, b.Shape, b.Pose, max, out float f, out var p, out var n, out int sk)) return true;
                if (f > Best || (f == Best && Body >= 0 && body >= Body)) return true;
                Best = f;
                Position = p;
                Normal = n;
                Body = body;
                SubKey = sk;
                Material = Store->HitMaterial(b.Shape, sk, b.Material);
                maxFraction = f;
                return true;
            }
        }

        static bool Narrowphase(in ShapeStore store, in Shape cs, in Pose start, in V3 translation, int targetShape, in Pose targetPose, float maxFraction, out float fraction, out V3 position, out V3 normal, out int subKey)
        {
            ref var ts = ref store.Shapes.Ptr[targetShape];
            subKey = 0;
            if (ts.IsConvex)
            {
                var mc = Convex.FromShape(store, cs, start);
                var tc = Convex.FromShape(store, ts, targetPose);
                if (!Narrow.CastConvex(mc, translation, tc, maxFraction, out fraction, out position, out normal)) return false;
                if (!Gjk.HasClosedForm(mc.Type, tc.Type)) Narrow.SnapFaceNormal(store, ts, tc, position, ref normal);
                return true;
            }
            if (ts.Type == ShapeType.Heightfield && ShapeTraverse.HeightfieldClear(store, ts, cs, start, translation, targetPose, maxFraction))
            {
                fraction = maxFraction;
                position = default;
                normal = default;
                return false;
            }
            return Narrow.CastShapeTraverse(store, cs, start, translation, ts, targetPose, maxFraction, out fraction, out position, out normal, out subKey);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        public static bool Impact(in World world, in ProjectileHit hit, float impulseScale, out Push push)
        {
            push = default;
            if ((uint)hit.Body >= (uint)world.Bodies.Length) return false;
            ref var b = ref world.Bodies.Ptr[hit.Body];
            if (!b.IsAlive || !b.IsDynamic || (b.Flags & BodyFlags.Kinematic) != 0) return false;
            if (hit.Mass * impulseScale == 0f) return false;
            ref var mo = ref world.Motions.Ptr[hit.Body];
            var frame = b.Pose.rot * mo.CenterOfMass.rot;
            var com = b.Pose.Apply(mo.CenterOfMass.pos);
            var r = hit.Position - com;
            var rel = hit.Velocity - (mo.Linear + M.Cross(frame * mo.Angular, r));
            float s2 = M.Dot(rel, rel);
            if (!(s2 > 0f)) return false;
            var arm = M.Conjugate(frame) * M.Cross(r, rel);
            float turn = arm.x * arm.x * mo.InvInertia.x + arm.y * arm.y * mo.InvInertia.y + arm.z * arm.z * mo.InvInertia.z;
            var impulse = rel * (hit.Mass * s2 * impulseScale / (s2 * (1f + hit.Mass * mo.InvMass) + hit.Mass * turn));
            push.Body = hit.Body;
            push.Impulse = impulse;
            push.AngularImpulse = M.Cross(r, impulse);
            return true;
        }
    }
}
