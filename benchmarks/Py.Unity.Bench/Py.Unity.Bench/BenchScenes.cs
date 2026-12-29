using System;

namespace Py.Unity.Bench
{
    public enum ShapeKind : byte
    {
        Box,
        Sphere
    }

    public enum SceneCheck : byte
    {
        Pile,
        Pyramid,
        Tower,
        Chain,
        Rays
    }

    public struct BodySpec
    {
        public ShapeKind Kind;
        public V3 HalfExtents;
        public float Radius;
        public Pose Pose;
        public bool Dynamic;
        public float Mass;
    }

    public struct BallJointSpec
    {
        public int BodyA;
        public V3 AnchorA;
        public int BodyB;
        public V3 AnchorB;
    }

    public sealed class SceneSpec
    {
        public string Name = "";
        public SceneCheck Check;
        public BodySpec[] Bodies = Array.Empty<BodySpec>();
        public BallJointSpec[] Joints = Array.Empty<BallJointSpec>();
        public V3 Gravity = new V3(0f, -9.81f, 0f);
        public int Ticks;
        public int TopBody = -1;
        public bool PySleepRow;

        public int DynamicCount
        {
            get
            {
                int dynamicBodies = 0;
                for (int i = 0; i < Bodies.Length; i++) if (Bodies[i].Dynamic) dynamicBodies++;
                return dynamicBodies;
            }
        }
    }

    public static class BenchScenes
    {
        public const float BoxHalf = 0.5f;
        public const float LinkSpacing = 0.3f;

        static BodySpec Ground(float halfWidth) => new BodySpec
        {
            Kind = ShapeKind.Box,
            HalfExtents = new V3(halfWidth, 0.5f, halfWidth),
            Pose = new Pose(Q.Identity, new V3(0f, -0.5f, 0f))
        };

        static BodySpec Box(V3 at, Q rotation) => new BodySpec
        {
            Kind = ShapeKind.Box,
            HalfExtents = new V3(BoxHalf),
            Pose = new Pose(rotation, at),
            Dynamic = true,
            Mass = 1f
        };

        static BodySpec Sphere(V3 at, float radius) => new BodySpec
        {
            Kind = ShapeKind.Sphere,
            Radius = radius,
            Pose = new Pose(Q.Identity, at),
            Dynamic = true,
            Mass = 1f
        };

        public static SceneSpec Pile(int count, ShapeKind kind)
        {
            int layers = 4;
            int side = (int)MathF.Ceiling(MathF.Sqrt(count / (float)layers));
            var bodies = new BodySpec[count + 1];
            bodies[0] = Ground(side * 0.6f + 10f);
            ulong seed = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < count; i++)
            {
                int layer = i / (side * side);
                int cell = i % (side * side);
                int x = cell % side, z = cell / side;
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                float jitterX = ((seed >> 40) * (1f / 16777216f) - 0.5f) * 0.2f;
                float jitterZ = (((seed >> 16) & 0xffffff) * (1f / 16777216f) - 0.5f) * 0.2f;
                var at = new V3((x - side * 0.5f) * 1.2f + jitterX, 0.6f + layer * 1.3f, (z - side * 0.5f) * 1.2f + jitterZ);
                var rotation = M.Normalize(M.EulerXyz(new V3(jitterX * 0.5f, jitterZ * 3f, jitterZ * 0.5f)));
                bodies[i + 1] = kind == ShapeKind.Box ? Box(at, rotation) : Sphere(at, BoxHalf);
            }
            string shapeName = kind == ShapeKind.Box ? "boxes" : "spheres";
            return new SceneSpec { Name = $"pile of {count} {shapeName}", Check = SceneCheck.Pile, Bodies = bodies, Ticks = 300, PySleepRow = true };
        }

        public static SceneSpec Pyramid(int baseCount)
        {
            int count = baseCount * (baseCount + 1) / 2;
            var bodies = new BodySpec[count + 1];
            bodies[0] = Ground(baseCount + 10f);
            int next = 1;
            for (int row = 0; row < baseCount; row++)
            {
                int inRow = baseCount - row;
                for (int i = 0; i < inRow; i++)
                    bodies[next++] = Box(new V3((i - (inRow - 1) * 0.5f) * 2f * BoxHalf, BoxHalf + row * 2f * BoxHalf, 0f), Q.Identity);
            }
            return new SceneSpec { Name = $"pyramid of {count} boxes", Check = SceneCheck.Pyramid, Bodies = bodies, Ticks = 600, TopBody = count, PySleepRow = true };
        }

        public static SceneSpec Tower(int height)
        {
            var bodies = new BodySpec[height + 1];
            bodies[0] = Ground(20f);
            for (int i = 0; i < height; i++) bodies[i + 1] = Box(new V3(0f, BoxHalf + i * 2f * BoxHalf, 0f), Q.Identity);
            return new SceneSpec { Name = $"tower of {height} boxes", Check = SceneCheck.Tower, Bodies = bodies, Ticks = 600, TopBody = height, PySleepRow = true };
        }

        public static SceneSpec Chains(int chains, int links)
        {
            var bodies = new BodySpec[chains * links + 1];
            var joints = new BallJointSpec[chains * links];
            bodies[0] = Ground(chains + links);
            float topY = links * LinkSpacing + 2f;
            var anchorLeft = new V3(-LinkSpacing * 0.5f, 0f, 0f);
            var anchorRight = new V3(LinkSpacing * 0.5f, 0f, 0f);
            for (int c = 0; c < chains; c++)
            {
                var top = new V3(0f, topY, c * 1f - chains * 0.5f);
                for (int l = 0; l < links; l++)
                {
                    int body = 1 + c * links + l;
                    bodies[body] = Sphere(new V3(top.x + (l + 0.5f) * LinkSpacing, top.y, top.z), 0.1f);
                    joints[c * links + l] = l == 0
                        ? new BallJointSpec { BodyA = body, AnchorA = anchorLeft, BodyB = -1, AnchorB = top }
                        : new BallJointSpec { BodyA = body, AnchorA = anchorLeft, BodyB = body - 1, AnchorB = anchorRight };
                }
            }
            return new SceneSpec { Name = $"{chains} ball-joint chains of {links}", Check = SceneCheck.Chain, Bodies = bodies, Joints = joints, Ticks = 600 };
        }

        public static SceneSpec RayField(int side)
        {
            var bodies = new BodySpec[side * side];
            ulong seed = 0xD1B54A32D192ED03ul;
            for (int i = 0; i < bodies.Length; i++)
            {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                float a = (seed >> 40) * (1f / 16777216f);
                float b = ((seed >> 16) & 0xffffff) * (1f / 16777216f);
                var at = new V3((i % side - side * 0.5f) * 2f, a * 4f, (i / side - side * 0.5f) * 2f);
                var rotation = M.Normalize(M.EulerXyz(new V3(a * 3f, b * 6f, (a - b) * 2f)));
                var body = (i & 1) == 0 ? Box(at, rotation) : Sphere(at, 0.4f + 0.3f * b);
                body.HalfExtents = new V3(0.3f + 0.4f * a, 0.3f + 0.4f * b, 0.5f);
                body.Dynamic = (i & 2) == 0;
                bodies[i] = body;
            }
            return new SceneSpec { Name = $"ray field of {bodies.Length} bodies", Check = SceneCheck.Rays, Bodies = bodies, Gravity = V3.Zero, Ticks = 1 };
        }

        public static void Rays(int count, float halfWidth, V3[] starts, V3[] ends)
        {
            ulong seed = 0x2545F4914F6CDD1Dul;
            for (int i = 0; i < count; i++)
            {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                float a = (seed >> 40) * (1f / 16777216f);
                float b = ((seed >> 16) & 0xffffff) * (1f / 16777216f);
                float c = ((seed >> 4) & 0xfff) * (1f / 4096f);
                starts[i] = new V3((a - 0.5f) * 2f * halfWidth, 20f, (b - 0.5f) * 2f * halfWidth);
                ends[i] = new V3(starts[i].x + (c - 0.5f) * 30f, -5f, starts[i].z + (a - b) * 30f);
            }
        }
    }
}
