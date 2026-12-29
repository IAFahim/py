using System;

namespace Py.Character
{
    [Serializable]
    public struct OrbitCamera
    {
        public float Yaw;
        public float Pitch;
        public float Distance;
        public float Free;
    }

    [Serializable]
    public struct OrbitSettings
    {
        public float MinPitch;
        public float MaxPitch;
        public float MinDistance;
        public float MaxDistance;
        public float RotationSpeed;
        public float ZoomSpeed;
        public float OutSharpness;

        public static OrbitSettings Default => new OrbitSettings
        {
            MinPitch = -1.4f,
            MaxPitch = 1.4f,
            MinDistance = 1f,
            MaxDistance = 10f,
            RotationSpeed = 1f,
            ZoomSpeed = 1f,
            OutSharpness = 10f
        };
    }

    public static class OrbitCameras
    {
        public static void Turn(ref OrbitCamera camera, in OrbitSettings settings, float yaw, float pitch, float zoom)
        {
            float a = camera.Yaw + yaw * settings.RotationSpeed;
            if (a > M.Pi)
            {
                float once = a - M.TwoPi;
                if (once <= M.Pi) a = once;
                else
                {
                    a %= M.TwoPi;
                    if (a > M.Pi) a -= M.TwoPi;
                }
            }
            else if (a < -M.Pi)
            {
                float once = a + M.TwoPi;
                if (once >= -M.Pi) a = once;
                else
                {
                    a %= M.TwoPi;
                    if (a < -M.Pi) a += M.TwoPi;
                }
            }
            camera.Yaw = a;
            camera.Pitch = M.Clamp(camera.Pitch + pitch * settings.RotationSpeed, settings.MinPitch, settings.MaxPitch);
            camera.Distance = M.Clamp(camera.Distance + zoom * settings.ZoomSpeed, settings.MinDistance, settings.MaxDistance);
        }

        public static Q Rotation(V3 up, V3 forward, float yaw, float pitch)
        {
            var frame = CharacterMath.CreateRotationWithUpPriority(up, forward);
            return frame * M.AxisAngle(V3.Up, yaw) * M.AxisAngle(V3.Right, pitch);
        }

        public static float Obstruct<TQ>(in TQ queries, int sphere, V3 target, V3 direction, float distance, Filter filter, int ignoreBody) where TQ : struct, IQueries
        {
            if (distance <= 0f) return 0f;
            var input = new CastInput(sphere, new Pose(Q.Identity, target), direction * distance, filter, ignoreBody);
            var c = new ClosestCollector<CastHit>(1f);
            return queries.CastShape(input, ref c) && c.Count > 0 ? c.Hit.Fraction * distance : distance;
        }

        public static float Smooth(float current, float free, float sharpness, float dt)
        {
            if (free <= current || sharpness <= 0f) return free;
            return current + (free - current) * CharacterMath.GetSharpnessInterpolant(sharpness, dt);
        }

        public static Pose Place(V3 target, Q rotation, float distance) => new Pose(rotation, target - rotation * V3.Forward * distance);

        public static Pose Update<TQ>(ref OrbitCamera camera, in OrbitSettings settings, in TQ queries, int sphere, V3 target, V3 up, V3 forward, Filter filter, int ignoreBody, float dt) where TQ : struct, IQueries
        {
            var rot = Rotation(up, forward, camera.Yaw, camera.Pitch);
            float free = Obstruct(queries, sphere, target, -(rot * V3.Forward), camera.Distance, filter, ignoreBody);
            camera.Free = Smooth(camera.Free, free, settings.OutSharpness, dt);
            return Place(target, rot, camera.Free);
        }
    }
}
