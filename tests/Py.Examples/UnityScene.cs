using Py;
using Py.Examples;
using UnityEngine;

public sealed class PyScene : MonoBehaviour
{
    public Transform[] crates = new Transform[0];
    World world;
    int[] bodies = new int[0];

    void Awake()
    {
        world = FirstScene.CreateWorld(Time.fixedDeltaTime);
        FirstScene.AddGround(ref world);
        bodies = new int[crates.Length];
        for (int i = 0; i < crates.Length; i++)
        {
            Vector3 p = crates[i].position;
            bodies[i] = FirstScene.AddCrate(ref world, new V3(p.x, p.y, p.z), 0.5f);
        }
    }

    void FixedUpdate()
    {
        world.Step();
        for (int i = 0; i < bodies.Length; i++)
        {
            Py.Pose pose = FirstScene.PoseOf(world, bodies[i]);
            crates[i].SetPositionAndRotation(
                new Vector3(pose.pos.x, pose.pos.y, pose.pos.z),
                new Quaternion(pose.rot.x, pose.rot.y, pose.rot.z, pose.rot.w));
        }
    }

    void OnDestroy() => world.Dispose();
}

namespace UnityEngine
{
    public class MonoBehaviour
    {
    }

    public struct Pose
    {
        public Vector3 position;
        public Quaternion rotation;
    }

    public static class Time
    {
        public static float fixedDeltaTime = 0.02f;
    }

    public struct Vector3
    {
        public float x, y, z;

        public Vector3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    public struct Quaternion
    {
        public float x, y, z, w;

        public Quaternion(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }
    }

    public sealed class Transform
    {
        public Vector3 position;
        public Quaternion rotation;

        public void SetPositionAndRotation(Vector3 p, Quaternion r)
        {
            position = p;
            rotation = r;
        }
    }
}
