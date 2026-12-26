#if PY_ENTITIES && UNITY_EDITOR
using System;
using System.Collections.Generic;
using Py.Vehicles;

[assembly: System.Runtime.CompilerServices.InternalsVisibleTo("Py.Unity.Export.Tests")]

namespace Py.Unity
{
    [Serializable]
    internal sealed class PyRigidScene
    {
        public int Version = 1;
        public PyWorldSettings World;
        public List<RigidBody> Bodies = new List<RigidBody>();
        public List<Constraint> Joints = new List<Constraint>();
        public List<Character> Characters = new List<Character>();
        public List<Vehicle> Vehicles = new List<Vehicle>();
        public List<Zone> Zones = new List<Zone>();
        public List<Anchor> Anchors = new List<Anchor>();

        [Serializable]
        internal sealed class RigidBody
        {
            public string Id = "";
            public PyBodyDefinition Definition;
        }

        [Serializable]
        internal sealed class Constraint
        {
            public string Id = "";
            public string BodyA = "";
            public string BodyB = "";
            public int Order;
            public JointType Type;
            public Pose FrameA;
            public Pose FrameB;
            public float MinDistance;
            public float MaxDistance;
            public float LowerAngle;
            public float UpperAngle;
            public float BreakImpulse;
            public bool EnableLimit;
            public bool EnableMotor;
            public float MotorSpeed;
            public float MaxMotorTorque;
            public bool EnableDrive;
            public float TargetPosition;
            public float Stiffness;
            public float Damping;
            public float MaxForce;
        }

        [Serializable]
        internal sealed class Character
        {
            public string Id = "";
            public Pose Pose;
            public PyCharacterDefinition Definition;
            public PyCharacterControl Control;
            public PyPlatformerDefinition? Platformer;
        }

        [Serializable]
        internal sealed class Vehicle
        {
            public string Id = "";
            public Pose Pose;
            public PyVehicleDefinition Definition;
            public WheelSpec[] Wheels = Array.Empty<WheelSpec>();
            public float[] Table = Array.Empty<float>();
        }

        [Serializable]
        internal sealed class Zone
        {
            public string Id = "";
            public PyPlatformerZone Definition;
        }

        [Serializable]
        internal sealed class Anchor
        {
            public string Id = "";
            public string Body = "";
            public V3 Point;
        }
    }
}
#endif
