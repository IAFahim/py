using System;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;
using Py;
using Py.Character;
using Py.Vehicles;

namespace Py.Golden
{
    public static unsafe class Scenarios
    {
        public static readonly string[] Names = { "pile", "crowd", "town", "cars", "pile-persist", "town-rest", "soak", "town-lod", "town-planar" };

        public static int DefaultTicks(string name) => name switch
        {
            "pile" => 600,
            "pile-persist" => 600,
            "crowd" => 300,
            "town" => 300,
            "town-rest" => 300,
            "town-lod" => 300,
            "town-planar" => 300,
            "soak" => 1200,
            _ => 300
        };

        public static ulong[] Run(string name, int ticks, int workers) => name switch
        {
            "pile" => Pile(ticks, workers, false),
            "pile-persist" => Pile(ticks, workers, true),
            "crowd" => CrowdRun(ticks, workers),
            "town" => Town(ticks, workers, false, false, false),
            "town-rest" => Town(ticks, workers, true, false, false),
            "town-lod" => Town(ticks, workers, false, true, false),
            "town-planar" => Town(ticks, workers, false, false, true),
            "cars" => Cars(ticks, workers),
            "soak" => Soak.Run(ticks, workers),
            _ => throw new ArgumentException(name)
        };

        public static string Format(string name, ulong[] digests)
        {
            var sb = new StringBuilder();
            for (int t = 0; t < digests.Length / 2; t++)
                sb.Append(name).Append(' ').Append(t).Append(' ').Append(digests[2 * t].ToString("X16")).Append(' ').Append(digests[2 * t + 1].ToString("X16")).Append('\n');
            return sb.ToString();
        }

        static ulong Next(ref ulong s)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return s;
        }

        static float F(ref ulong s) => (Next(ref s) >> 40) * (1f / 16777216f);

        static float R(ref ulong s, float lo, float hi) => lo + (hi - lo) * F(ref s);

        static ulong Bits(ulong h, float f) => PyHash.Mix(h ^ *(uint*)&f);

        static ulong Bits(ulong h, V3 v) => Bits(Bits(Bits(h, v.x), v.y), v.z);

        static ulong Bits(ulong h, Q q) => Bits(Bits(Bits(Bits(h, q.x), q.y), q.z), q.w);

        static ulong Bits(ulong h, int v) => PyHash.Mix(h ^ (uint)v);

        static float Height(float x, float z) => M.Sin(x * 0.21f) * 0.8f + M.Cos(z * 0.17f) * 0.6f + M.Sin((x - z) * 0.53f) * 0.15f;

        static int Terrain(ref World w, int size, float cell)
        {
            var h = new float[size * size];
            for (int z = 0; z < size; z++)
                for (int x = 0; x < size; x++) h[z * size + x] = Height(x * cell, z * cell);
            return w.Shapes.AddHeightfield(h, size, size, new V3(cell, 1f, cell));
        }

        static ulong[] Pile(int ticks, int workers, bool persist)
        {
            var w = World.Create(512);
            w.Solver.PersistentContacts = persist;
            var rays = (RayCastInput*)NativeMemory.Alloc((nuint)(64 * sizeof(RayCastInput)));
            var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(64 * sizeof(RayCastHit)));
            var outp = new ulong[ticks * 2];
            try
            {
                ulong s = 0xC0FFEE1234ul;
                int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity);
                w.AddStatic(ground, Pose.Identity, Filter.Default);
                int field = Terrain(ref w, 33, 0.75f);
                w.AddStatic(field, new Pose(Q.Identity, new V3(8f, -0.4f, -12f)), Filter.Default);
                var tri = new V3[] { new V3(-6f, 0.2f, 6f), new V3(-2f, 1.2f, 6f), new V3(-6f, 0.2f, 10f), new V3(-2f, 0.2f, 10f) };
                int mesh = w.Shapes.AddMesh(tri, new[] { 0, 1, 2, 2, 1, 3 });
                w.AddStatic(mesh, Pose.Identity, Filter.Default);
                int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
                int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
                int cap = w.Shapes.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.25f);
                int cyl = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.35f, 0.3f, 12);
                var pts = new V3[] { new V3(0.5f, 0f, 0f), new V3(-0.4f, 0.1f, 0.3f), new V3(0f, 0.5f, -0.2f), new V3(0.1f, -0.4f, 0.4f), new V3(-0.2f, -0.3f, -0.4f), new V3(0.3f, 0.3f, 0.3f) };
                int hull = w.Shapes.AddConvexHull(pts);
                int part = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.08f, 0.5f), Q.Identity);
                int leg = w.Shapes.AddBox(V3.Zero, new V3(0.06f, 0.3f, 0.06f), Q.Identity);
                var kids = new ChildShape[]
                {
                    new ChildShape { Local = new Pose(Q.Identity, new V3(0f, 0.3f, 0f)), Shape = part },
                    new ChildShape { Local = new Pose(Q.Identity, new V3(0.4f, 0f, 0.4f)), Shape = leg },
                    new ChildShape { Local = new Pose(Q.Identity, new V3(-0.4f, 0f, 0.4f)), Shape = leg },
                    new ChildShape { Local = new Pose(Q.Identity, new V3(0.4f, 0f, -0.4f)), Shape = leg },
                    new ChildShape { Local = new Pose(Q.Identity, new V3(-0.4f, 0f, -0.4f)), Shape = leg },
                };
                int table = w.Shapes.AddCompound(kids);
                var shapes = new[] { box, ball, cap, cyl, hull, table };
                int slick = w.AddMaterial(new Material { Friction = 0.1f, Restitution = 0.4f, FrictionCombine = CombinePolicy.Minimum, RestitutionCombine = CombinePolicy.Maximum, Response = CollisionResponse.CollideRaiseEvents });
                for (int i = 0; i < 180; i++)
                {
                    int shape = shapes[i % shapes.Length];
                    var pos = new V3(R(ref s, -5f, 5f), 0.6f + i * 0.22f, R(ref s, -5f, 5f));
                    var rot = M.Normalize(M.EulerXyz(new V3(R(ref s, -3f, 3f), R(ref s, -3f, 3f), R(ref s, -3f, 3f))));
                    int id = w.AddDynamic(shape, new Pose(rot, pos), R(ref s, 0.5f, 4f), Filter.Default, (ushort)(i % 4 == 0 ? slick : 0));
                    if (i % 5 == 0) w.BodyRef(id).Flags |= BodyFlags.ReportContacts;
                    if (i > 0 && i % 7 == 0) w.AddJoint(Joint.Ball(id - 1, new V3(0.3f, 0f, 0f), id, new V3(-0.3f, 0f, 0f)));
                    if (i % 11 == 0) w.AddJoint(Joint.Rope(id, V3.Zero, Joint.World, pos + new V3(0f, 2f, 0f), 3f));
                    if (i % 13 == 0) w.AddSpan(new ModeSpan { Body = id, StartTick = 40 + i, EndTick = 90 + i, SetMode = Modes.NoGravity });
                }
                int arm = w.AddDynamic(box, new Pose(Q.Identity, new V3(12f, 3f, 12f)), 2f, Filter.Default);
                var hinge = Joint.Hinge(Joint.World, new Pose(Q.Identity, new V3(12f, 3f, 11.5f)), arm, new Pose(Q.Identity, new V3(0f, 0f, -0.5f)), -1f, 1f);
                hinge.EnableMotor = 1;
                hinge.MotorSpeed = 2f;
                hinge.MaxMotorTorque = 30f;
                w.AddJoint(hinge);
                int welded = w.AddDynamic(ball, new Pose(Q.Identity, new V3(12f, 3f, 13.5f)), 1f, Filter.Default);
                w.AddJoint(Joint.Fixed(arm, new Pose(Q.Identity, new V3(0f, 0f, 0.75f)), welded, new Pose(Q.Identity, new V3(0f, 0f, -0.75f))));
                int lift = w.AddKinematic(part, new Pose(Q.Identity, new V3(-12f, 0.2f, -12f)), Filter.Default);
                for (int i = 0; i < 64; i++)
                {
                    float x = (i % 8) * 1.4f - 5f, z = (i / 8) * 1.4f - 5f;
                    rays[i] = new RayCastInput { Origin = new V3(x, 30f, z), Direction = M.Normalize(new V3(0.05f, -1f, 0.02f)), MaxDistance = 40f, Filter = Filter.Default, IgnoreBody = -1 };
                }
                for (int t = 0; t < ticks; t++)
                {
                    var r = 0x9E3779B97F4A7C15ul ^ (ulong)(t * 7919 + 1);
                    int n = w.Bodies.Length;
                    if (t % 3 == 0)
                    {
                        int body = 4 + (int)(Next(ref r) % (ulong)(n - 4));
                        w.AddPush(new Push { Body = body, Impulse = new V3(R(ref r, -2f, 2f), R(ref r, 0f, 3f), R(ref r, -2f, 2f)), AngularImpulse = new V3(R(ref r, -0.2f, 0.2f), 0f, 0f) });
                    }
                    int f = 4 + (int)(Next(ref r) % (ulong)(n - 4));
                    w.ForceX[f] = R(ref r, -20f, 20f);
                    w.ForceY[f] = R(ref r, 0f, 40f);
                    w.TorqueZ[f] = R(ref r, -3f, 3f);
                    w.MotionRef(lift).Linear = new V3(0f, (t % 240) < 120 ? 0.5f : -0.5f, 0f);
                    if (t == 300) w.Remove(n / 2);
                    if (t == 350) w.AddDynamic(hull, new Pose(Q.Identity, new V3(0f, 9f, 0f)), 1f, Filter.Default);
                    w.Step(workers);
                    w.CastRays(rays, hits, 0, 64);
                    ulong q = PyHash.Step;
                    for (int i = 0; i < 64; i++)
                    {
                        q = Bits(q, hits[i].Body);
                        q = Bits(q, hits[i].Distance);
                        q = Bits(q, hits[i].Normal);
                        q = Bits(q, hits[i].SubKey);
                    }
                    q = Bits(q, w.Events.Length);
                    for (int i = 0; i < w.Events.Length; i++)
                    {
                        q = Bits(q, w.Events[i].BodyA);
                        q = Bits(q, w.Events[i].BodyB);
                        q = Bits(q, (int)w.Events[i].Kind);
                    }
                    q = Bits(q, w.AwakeCount);
                    outp[2 * t] = w.Digest(workers);
                    outp[2 * t + 1] = q;
                }
                return outp;
            }
            finally
            {
                NativeMemory.Free(rays);
                NativeMemory.Free(hits);
                w.Dispose();
            }
        }

        static ulong[] CrowdRun(int ticks, int workers)
        {
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            var c = (Crowd*)NativeMemory.AllocZeroed((nuint)sizeof(Crowd));
            var outp = new ulong[ticks * 2];
            try
            {
                *w = World.Create(256);
                const int size = 65;
                const float cell = 1f;
                int field = Terrain(ref *w, size, cell);
                w->AddStatic(field, Pose.Identity, Filter.Default);
                float span = (size - 1) * cell;
                int wall = w->Shapes.AddBox(V3.Zero, new V3(span * 0.5f, 3f, 0.5f), Q.Identity);
                w->AddStatic(wall, new Pose(Q.Identity, new V3(span * 0.5f, 1f, -0.5f)), Filter.Default);
                w->AddStatic(wall, new Pose(Q.Identity, new V3(span * 0.5f, 1f, span + 0.5f)), Filter.Default);
                w->AddStatic(wall, new Pose(M.AxisAngle(V3.Up, M.Pi * 0.5f), new V3(-0.5f, 1f, span * 0.5f)), Filter.Default);
                w->AddStatic(wall, new Pose(M.AxisAngle(V3.Up, M.Pi * 0.5f), new V3(span + 0.5f, 1f, span * 0.5f)), Filter.Default);
                int post = w->Shapes.AddCylinder(V3.Zero, Q.Identity, 0.6f, 2f, 10);
                int rock = w->Shapes.AddBox(V3.Zero, new V3(0.8f, 0.6f, 0.5f), Q.Identity);
                ulong s = 0xA11CEul;
                for (int i = 0; i < 60; i++)
                {
                    var at = new V3(R(ref s, 3f, span - 3f), 0f, R(ref s, 3f, span - 3f));
                    at.y = Height(at.x, at.z);
                    w->AddStatic(i % 2 == 0 ? post : rock, new Pose(M.AxisAngle(V3.Up, R(ref s, 0f, 3f)), at), Filter.Default);
                }
                w->UpdateBroadphase();
                int sphere = w->Shapes.AddSphere(V3.Zero, 0.4f);
                const int count = 2048;
                *c = Crowd.Create(count, sphere, 0.4f, Filter.Default);
                for (int i = 0; i < count; i++)
                {
                    float x = 1.5f + (i % 45) * 1.35f, z = 1.5f + (i / 45) * 1.35f;
                    c->Place(i, new V3(x, Height(x, z) + 0.4f, z), (i * 2.399963f) % (2f * M.Pi), 1.2f + (i % 5) * 0.3f);
                }
                for (int t = 0; t < ticks; t++)
                {
                    if (workers <= 1) Crowd.Step(w, c, 0, count, 1f / 60f);
                    else
                    {
                        var wp = (IntPtr)w;
                        var cp = (IntPtr)c;
                        int per = (count + workers - 1) / workers;
                        Parallel.For(0, workers, k => Crowd.Step((World*)wp, (Crowd*)cp, k * per, Math.Min(count, (k + 1) * per), 1f / 60f));
                    }
                    outp[2 * t] = w->Digest();
                    outp[2 * t + 1] = c->Digest();
                }
                return outp;
            }
            finally
            {
                c->Dispose();
                w->Dispose();
                NativeMemory.Free(c);
                NativeMemory.Free(w);
            }
        }

        static uint Mix32(uint h)
        {
            h ^= h >> 16;
            h *= 0x7feb352du;
            h ^= h >> 15;
            h *= 0x846ca68bu;
            h ^= h >> 16;
            return h;
        }

        static ulong[] Town(int ticks, int workers, bool rest, bool lod, bool planar)
        {
            const float dt = 1f / 60f;
            const int count = 196;
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            var sys = (CharacterSystem*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterSystem));
            var ctx = (CharacterContext*)NativeMemory.AlignedAlloc((nuint)(sizeof(CharacterContext) * workers), 64);
            NativeMemory.Clear(ctx, (nuint)(sizeof(CharacterContext) * workers));
            var outp = new ulong[ticks * 2];
            var inputs = new Buf<BasicInput>(count);
            try
            {
                *w = World.Create(1024);
                *sys = CharacterSystem.Create(count);
                sys->Rest.Enabled = rest;
                sys->PlanarGround = planar;
                for (int i = 0; i < workers; i++) ctx[i] = CharacterContext.Create(32, i);
                var rules = BasicRules.Create(inputs);
                var p = StepParams.Default;
                p.StepHandling = true;
                p.MaxStepHeight = 0.5f;
                rules.Base.StepAndSlope = p;
                int side = 14;
                float spacing = 3f, span = side * spacing, edge = span * 0.5f + 6f;
                int floor = w->Shapes.AddBox(default, new V3(edge, 0.5f, edge), Q.Identity);
                w->AddStatic(floor, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
                int wallX = w->Shapes.AddBox(default, new V3(0.5f, 3f, edge), Q.Identity);
                int wallZ = w->Shapes.AddBox(default, new V3(edge, 3f, 0.5f), Q.Identity);
                w->AddStatic(wallX, new Pose(Q.Identity, new V3(edge, 3f, 0f)), Filter.Default);
                w->AddStatic(wallX, new Pose(Q.Identity, new V3(-edge, 3f, 0f)), Filter.Default);
                w->AddStatic(wallZ, new Pose(Q.Identity, new V3(0f, 3f, edge)), Filter.Default);
                w->AddStatic(wallZ, new Pose(Q.Identity, new V3(0f, 3f, -edge)), Filter.Default);
                int step = w->Shapes.AddBox(default, new V3(0.6f, 0.15f, 0.6f), Q.Identity);
                int ramp = w->Shapes.AddBox(default, new V3(1f, 0.3f, 1f), Q.Identity);
                int pillar = w->Shapes.AddBox(default, new V3(0.25f, 1f, 0.25f), Q.Identity);
                int crate = w->Shapes.AddBox(default, new V3(0.4f, 0.4f, 0.4f), Q.Identity);
                int cells = side / 2;
                for (int gx = 0; gx < cells; gx++)
                    for (int gz = 0; gz < cells; gz++)
                    {
                        var c = new V3(-span * 0.5f + (gx + 0.5f) * spacing * 2f + 1.5f, 0f, -span * 0.5f + (gz + 0.5f) * spacing * 2f + 1.5f);
                        switch ((gx * 7 + gz * 3) % 5)
                        {
                            case 0: w->AddStatic(step, new Pose(Q.Identity, c + new V3(0f, 0.15f, 0f)), Filter.Default); break;
                            case 1: w->AddStatic(ramp, new Pose(M.Normalize(M.EulerXyz(new V3(0.35f, 0.5f, 0f))), c), Filter.Default); break;
                            case 2: w->AddDynamic(crate, new Pose(Q.Identity, c + new V3(0f, 0.4f, 0f)), 2f, Filter.Default); break;
                            case 3: w->AddStatic(pillar, new Pose(Q.Identity, c + new V3(0f, 1f, 0f)), Filter.Default); break;
                        }
                    }
                int deck = w->Shapes.AddBox(default, new V3(2f, 0.25f, 2f), Q.Identity);
                int lift = w->AddKinematic(deck, new Pose(Q.Identity, new V3(0f, -0.2f, -edge + 3f)), Filter.Default);
                sys->AddPlatform(*w, lift);
                int capsule = w->Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
                for (int i = 0; i < count; i++)
                {
                    int x = i % side, z = i / side;
                    var pos = new V3(-span * 0.5f + x * spacing + 0.2f, 0.01f, -span * 0.5f + z * spacing + 0.2f);
                    sys->Add(ref *w, capsule, new Pose(M.AxisAngle(V3.Up, i * 0.37f), pos), Filter.Default, CharacterProperties.Default);
                    inputs.Add(default);
                }
                rules.Inputs = inputs;
                w->UpdateBroadphase();
                sys->EnsureMaps(*w);
                for (int t = 0; t < ticks; t++)
                {
                    uint phase = (uint)(t / 40);
                    for (int i = 0; i < count; i++)
                    {
                        uint h = Mix32((uint)i * 0x9e3779b9u ^ phase * 0x85ebca6bu);
                        float a = (h & 0xffff) * (M.Pi * 2f / 65536f);
                        M.SinCos(a, out float sn, out float cs);
                        float mag = ((h >> 16) & 3) == 0 ? 0f : 1f;
                        inputs.Ptr[i].Move = new V3(sn * mag, 0f, cs * mag);
                        inputs.Ptr[i].Jump = t % 40 == 0 && ((h >> 20) & 15) == 0;
                    }
                    if (lod) SetLod(sys, t, count);
                    w->MotionRef(lift).Linear = new V3(0f, 0f, (t % 200) < 100 ? 1.5f : -1.5f);
                    sys->UpdatePlatforms(*w);
                    sys->EnsureMaps(*w);
                    int per = (count + workers - 1) / workers;
                    for (int k = 0; k < workers; k++) sys->BeginRange(k * per, Math.Min(count, (k + 1) * per));
                    if (workers <= 1)
                    {
                        for (int i = 0; i < count; i++)
                        {
                            var st = sys->StepFor(w, sys, ctx, i, dt);
                            var env = new PyCharacterWorld(w, sys);
                            CharacterUpdate.UpdateCharacter(ref rules, ref env, ref st);
                        }
                    }
                    else
                    {
                        var wp = (IntPtr)w;
                        var sp = (IntPtr)sys;
                        var cp = (IntPtr)ctx;
                        var rl = rules;
                        Parallel.For(0, workers, k =>
                        {
                            var local = rl;
                            int a0 = k * per, a1 = Math.Min(count, (k + 1) * per);
                            for (int i = a0; i < a1; i++)
                            {
                                var st = ((CharacterSystem*)sp)->StepFor((World*)wp, (CharacterSystem*)sp, (CharacterContext*)cp + k, i, dt);
                                var env = new PyCharacterWorld((World*)wp, (CharacterSystem*)sp);
                                CharacterUpdate.UpdateCharacter(ref local, ref env, ref st);
                            }
                        });
                    }
                    sys->ApplyDeferredOrdered(ref *w, ctx, workers);
                    sys->WriteBack(ref *w);
                    w->Step(workers);
                    ulong q = PyHash.Step;
                    for (int i = 0; i < count; i++)
                    {
                        ref var b = ref sys->States.Ptr[i];
                        q = Bits(q, b.Pose.pos);
                        q = Bits(q, b.Pose.rot);
                        q = Bits(q, b.RelativeVelocity);
                        q = Bits(q, b.ParentVelocity);
                        q = Bits(q, b.GroundHit.Normal);
                        q = Bits(q, b.GroundHit.Body);
                        q = Bits(q, b.Parent);
                        q = Bits(q, b.IsGrounded ? 1 : 0);
                        if (lod)
                        {
                            ref var l = ref sys->Lods.Ptr[i];
                            q = Bits(q, l.Every | l.Target << 8 | l.Waited << 16);
                        }
                    }
                    outp[2 * t] = w->Digest(workers);
                    outp[2 * t + 1] = q;
                }
                return outp;
            }
            finally
            {
                for (int i = 0; i < workers; i++) ctx[i].Dispose();
                inputs.Dispose();
                sys->Dispose();
                w->Dispose();
                NativeMemory.AlignedFree(ctx);
                NativeMemory.Free(sys);
                NativeMemory.Free(w);
            }
        }

        static void SetLod(CharacterSystem* sys, int t, int count)
        {
            M.SinCos(t * 0.01f, out float sn, out float cs);
            var view = new V3(sn * 14f, 0f, cs * 14f);
            for (int i = 0; i < count; i++)
            {
                var d = sys->States.Ptr[i].Pose.pos - view;
                float sq = d.x * d.x + d.z * d.z;
                sys->SetUpdateEvery(i, i % 13 == 0 ? 8 : sq < 64f ? 1 : sq < 256f ? 2 : 4);
            }
        }

        static ulong[] Cars(int ticks, int workers)
        {
            const float dt = 1f / 60f;
            const int count = 24;
            const uint groundLayer = 1u, carLayer = 2u;
            var w = World.Create(256);
            var outp = new ulong[ticks * 2];
            try
            {
                int plane = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(400f, 0.5f, 400f), Q.Identity);
                w.AddStatic(plane, Pose.Identity, new Filter(groundLayer, 0xffffffffu));
                int bump = w.Shapes.AddBox(V3.Zero, new V3(3f, 0.12f, 0.4f), Q.Identity);
                for (int i = 0; i < 12; i++) w.AddStatic(bump, new Pose(Q.Identity, new V3(i * 4f - 20f, 0f, 18f + (i % 3) * 7f)), new Filter(groundLayer, 0xffffffffu));
                int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
                for (int i = 0; i < 10; i++) w.AddDynamic(crate, new Pose(Q.Identity, new V3(i * 3f - 15f, 0.5f, 40f)), 120f, new Filter(groundLayer, 0xffffffffu));
                int chassisShape = w.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
                int round = WheelShapes.AddRoundWheel(ref w.Shapes, 0.35f);
                var ids = new int[count];
                var chassis = new VehicleBody[count];
                var specs = new VehicleSpec[count];
                var states = new VehicleState[count];
                var inputs = new VehicleInput[count];
                var wheels = new WheelState[count * VehiclePresets.CarWheelCount];
                var wheelSpecs = new WheelSpec[count * VehiclePresets.CarWheelCount];
                var contacts = new WheelContact[count * VehiclePresets.CarWheelCount];
                var telemetry = new VehicleTelemetry[count];
                var table = new float[VehiclePresets.CarTableLength];
                VehiclePresets.WriteCarTable(table, 0);
                for (int v = 0; v < count; v++)
                {
                    int first = v * VehiclePresets.CarWheelCount;
                    specs[v] = VehiclePresets.Car(first, 0);
                    VehiclePresets.WriteCarWheels(wheelSpecs, first, true, v % 3 == 0);
                    for (int k = 0; k < VehiclePresets.CarWheelCount; k++)
                    {
                        wheelSpecs[first + k].Shape = v % 2 == 0 ? WheelShapes.Ray : round;
                        wheelSpecs[first + k].Filter = new Filter(groundLayer, groundLayer);
                    }
                    var at = new V3((v % 6) * 6f - 15f, 0.75f, (v / 6) * 10f - 20f);
                    int id = w.AddDynamic(chassisShape, new Pose(Q.Identity, at), VehiclePresets.CarMass, new Filter(carLayer, 0xffffffffu));
                    w.MotionRef(id).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
                    w.MotionRef(id).LinearDamping = 0f;
                    w.MotionRef(id).AngularDamping = 0f;
                    ids[v] = id;
                }
                w.UpdateBroadphase();
                for (int t = 0; t < ticks; t++)
                {
                    for (int v = 0; v < count; v++)
                    {
                        inputs[v].Throttle = ((t / 50 + v) & 3) == 0 ? 0f : 0.8f;
                        inputs[v].Brake = ((t / 50 + v) & 3) == 0 ? 0.6f : 0f;
                        inputs[v].Steering = ((t / 37 + v) % 3) - 1f;
                    }
                    if (workers <= 1) VehicleWorld.Step(in w, ids, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, dt, 0, count);
                    else
                    {
                        var world = w;
                        int per = (count + workers - 1) / workers;
                        Parallel.For(0, workers, k =>
                        {
                            int a0 = k * per, a1 = Math.Min(count, (k + 1) * per);
                            if (a0 < a1) VehicleWorld.Step(in world, ids, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, dt, a0, a1);
                        });
                    }
                    VehicleWorld.Store(ref w, ids, chassis, specs, telemetry, 0, count);
                    VehicleWorld.ApplyReactions(ref w, specs, telemetry, contacts);
                    w.FixedDelta = dt;
                    w.Step(workers);
                    ulong q = VehicleDigest.Start;
                    for (int v = 0; v < count; v++)
                    {
                        q = VehicleDigest.Mix(q, VehicleBody.Load(w.BodyRef(ids[v]).Pose, w.MotionRef(ids[v])));
                        q = VehicleDigest.Mix(q, in states[v]);
                    }
                    for (int k = 0; k < wheels.Length; k++) q = VehicleDigest.Mix(q, in wheels[k]);
                    outp[2 * t] = w.Digest(workers);
                    outp[2 * t + 1] = VehicleDigest.Finish(q);
                }
                return outp;
            }
            finally
            {
                w.Dispose();
            }
        }
    }
}
