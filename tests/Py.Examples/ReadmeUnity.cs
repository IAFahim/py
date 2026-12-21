using Py;
using UnityEngine;

public sealed class PyBalls : MonoBehaviour
{
    public Transform[] balls = new Transform[0];
    World world;
    int[] bodies = new int[0];

    void Awake()
    {
        world = World.Create();
        world.FixedDelta = Time.fixedDeltaTime;
        int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        world.AddStatic(floor, Py.Pose.Identity, Filter.Default);
        int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
        bodies = new int[balls.Length];
        for (int i = 0; i < balls.Length; i++)
        {
            Vector3 p = balls[i].position;
            bodies[i] = world.AddDynamic(sphere, new Py.Pose(Q.Identity, new V3(p.x, p.y, p.z)), 1f, Filter.Default);
        }
    }

    void FixedUpdate()
    {
        world.Step();
        for (int i = 0; i < bodies.Length; i++)
        {
            Py.Pose pose = world.Bodies[bodies[i]].Pose;
            balls[i].SetPositionAndRotation(
                new Vector3(pose.pos.x, pose.pos.y, pose.pos.z),
                new Quaternion(pose.rot.x, pose.rot.y, pose.rot.z, pose.rot.w));
        }
    }

    void OnDestroy() => world.Dispose();
}
