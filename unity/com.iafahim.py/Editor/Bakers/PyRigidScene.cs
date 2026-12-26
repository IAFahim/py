#if PY_ENTITIES && UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.Runtime.Serialization;
using Py.Vehicles;

[assembly: System.Runtime.CompilerServices.InternalsVisibleTo("Py.Unity.Export.Tests")]

namespace Py.Unity
{
    [DataContract]
    internal sealed class PyRigidScene
    {
        [DataMember] public int Version = 1;
        [DataMember] public PyWorldSettings World;
        [DataMember] public List<RigidBody> Bodies = new List<RigidBody>();
        [DataMember] public List<Constraint> Joints = new List<Constraint>();
        [DataMember] public List<Character> Characters = new List<Character>();
        [DataMember] public List<Vehicle> Vehicles = new List<Vehicle>();
        [DataMember] public List<Zone> Zones = new List<Zone>();
        [DataMember] public List<Anchor> Anchors = new List<Anchor>();

        [DataContract]
        internal sealed class RigidBody
        {
            [DataMember] public string Id = "";
            [DataMember] public PyBodyDefinition Definition;
        }

        [DataContract]
        internal sealed class Constraint
        {
            [DataMember] public string Id = "";
            [DataMember] public string BodyA = "";
            [DataMember] public string BodyB = "";
            [DataMember] public int Order;
            [DataMember] public JointType Type;
            [DataMember] public Pose FrameA;
            [DataMember] public Pose FrameB;
            [DataMember] public float MinDistance;
            [DataMember] public float MaxDistance;
            [DataMember] public float LowerAngle;
            [DataMember] public float UpperAngle;
            [DataMember] public float BreakImpulse;
            [DataMember] public bool EnableLimit;
            [DataMember] public bool EnableMotor;
            [DataMember] public float MotorSpeed;
            [DataMember] public float MaxMotorTorque;
            [DataMember] public bool EnableDrive;
            [DataMember] public float TargetPosition;
            [DataMember] public float Stiffness;
            [DataMember] public float Damping;
            [DataMember] public float MaxForce;
        }

        [DataContract]
        internal sealed class Character
        {
            [DataMember] public string Id = "";
            [DataMember] public Pose Pose;
            [DataMember] public PyCharacterDefinition Definition;
            [DataMember] public PyCharacterControl Control;
            [DataMember] public PyPlatformerDefinition? Platformer;
        }

        [DataContract]
        internal sealed class Vehicle
        {
            [DataMember] public string Id = "";
            [DataMember] public Pose Pose;
            [DataMember] public PyVehicleDefinition Definition;
            [DataMember] public WheelSpec[] Wheels = Array.Empty<WheelSpec>();
            [DataMember] public float[] Table = Array.Empty<float>();
        }

        [DataContract]
        internal sealed class Zone
        {
            [DataMember] public string Id = "";
            [DataMember] public PyPlatformerZone Definition;
        }

        [DataContract]
        internal sealed class Anchor
        {
            [DataMember] public string Id = "";
            [DataMember] public string Body = "";
            [DataMember] public V3 Point;
        }
    }
}
#endif
