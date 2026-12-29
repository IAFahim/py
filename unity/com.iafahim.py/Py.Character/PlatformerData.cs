using System;
using System.Runtime.InteropServices;

namespace Py.Character
{
    public enum PlatformerMode : byte
    {
        Ground,
        Air,
        Crouch,
        Dash,
        WallRun,
        LedgeHang,
        LedgeClimb,
        Climb,
        Swim,
        Fly,
        Rope,
        Glide,
        Roll
    }

    [Flags]
    public enum PlatformerButtons : byte
    {
        None = 0,
        Jump = 1,
        Crouch = 2,
        Dash = 4,
        Interact = 8,
        Fly = 16,
        Roll = 32
    }

    [Flags]
    public enum PlatformerAbilities : ushort
    {
        None = 0,
        Crouch = 1,
        Dash = 2,
        AirJump = 4,
        WallRun = 8,
        LedgeGrab = 16,
        Climb = 32,
        Swim = 64,
        Fly = 128,
        Rope = 256,
        JumpPad = 512,
        Glide = 1024,
        Roll = 2048,
        All = 4095
    }

    [Flags]
    public enum PlatformerFlags : byte
    {
        None = 0,
        Crouched = 1,
        Jumping = 2,
        InWater = 4,
        Launched = 8,
        Anchored = 16
    }

    [Serializable]
    public struct PlatformerInput
    {
        public V3 Move;
        public V3 Look;
        public PlatformerButtons Buttons;
    }

    [Serializable]
    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    public struct PlatformerState
    {
        public V3 Up;
        public V3 Gravity;
        public V3 Anchor;
        public V3 Normal;
        public float ModeTime;
        public float Coyote;
        public float JumpBuffer;
        public float HeldJump;
        public float DashTime;
        public float DashCooldown;
        public float WallCooldown;
        public float RopeLength;
        public V3 LocalAnchor;
        public V3 LocalNormal;
        public int AnchorBody;
        public float RollCooldown;
        public PlatformerMode Mode;
        public PlatformerButtons Held;
        public byte AirJumps;
        public byte AirDashes;
        public PlatformerFlags Flags;
        public byte Pad0;
        public byte Pad1;
        public byte Pad2;

        public static PlatformerState At(V3 up) => new PlatformerState { Up = up, Mode = PlatformerMode.Air, Coyote = 1e6f, AnchorBody = CharacterConstants.None };

        public readonly bool Crouched => (Flags & PlatformerFlags.Crouched) != 0;

        public readonly bool Anchored => (Flags & PlatformerFlags.Anchored) != 0;
    }

    [Serializable]
    public struct RopeAnchor
    {
        public int Body;
        public V3 Point;
    }

    [Serializable]
    public struct JumpPad
    {
        public Aabb Region;
        public V3 Velocity;
    }

    [Serializable]
    public struct PlatformerParams
    {
        public PlatformerAbilities Abilities;
        public float GroundMaxSpeed;
        public float GroundSharpness;
        public float CrouchMaxSpeed;
        public float AirAcceleration;
        public float AirMaxSpeed;
        public float AirDrag;
        public float RotationSharpness;
        public float UpSharpness;
        public float Radius;
        public float CenterHeight;
        public float JumpSpeed;
        public float AirJumpSpeed;
        public float HeldJumpAcceleration;
        public float MaxHeldJumpTime;
        public float CoyoteTime;
        public float JumpBufferTime;
        public byte AirJumps;
        public byte AirDashes;
        public byte ClimbTag;
        public byte JumpPadTag;
        public float DashSpeed;
        public float DashDuration;
        public float DashCooldown;
        public float DashEndSpeed;
        public float WallRunMinSpeed;
        public float WallRunMaxTime;
        public float WallRunGravityFactor;
        public float WallRunVerticalDrag;
        public float WallReach;
        public float WallMaxUpDot;
        public float WallJumpOut;
        public float WallJumpUp;
        public float WallCooldown;
        public float LedgeHandHeight;
        public float LedgeAbove;
        public float LedgeBelow;
        public float LedgeReach;
        public float LedgeInset;
        public float LedgeMaxRiseSpeed;
        public float LedgeClimbSpeed;
        public float LedgeMinHang;
        public float ClimbSpeed;
        public float ClimbReach;
        public float ClimbJumpOut;
        public float ClimbJumpUp;
        public float SwimMaxSpeed;
        public float SwimSharpness;
        public float SwimUpSpeed;
        public float SwimDrag;
        public float Buoyancy;
        public float SubmergeDepth;
        public float SwimSurfaceDepth;
        public float SwimJumpSpeed;
        public float SwimJumpDepth;
        public float FlyMaxSpeed;
        public float FlySharpness;
        public float JumpPadSpeed;
        public float RopeRange;
        public float RopeAirAcceleration;
        public float RopeJumpSpeed;
        public float GlideFallSpeed;
        public float GlideSpeed;
        public float GlideSharpness;
        public float GlideTurnRate;
        public float GlideGravityFactor;
        public float GlideBrake;
        public float RollSpeed;
        public float RollDuration;
        public float RollCooldown;
        public float RollFriction;
        public float RollMaxSpeed;
        public float RollTurnRate;
        public float ShimmySpeed;
        public float ShimmyLead;
        public float ShimmyMinNormalDot;
        public int StandShape;
        public int CrouchShape;

        public static PlatformerParams Default => new PlatformerParams
        {
            Abilities = PlatformerAbilities.All,
            GroundMaxSpeed = 10f,
            GroundSharpness = 15f,
            CrouchMaxSpeed = 4f,
            AirAcceleration = 50f,
            AirMaxSpeed = 10f,
            AirDrag = 0f,
            RotationSharpness = 25f,
            UpSharpness = 0f,
            Radius = 0.5f,
            CenterHeight = 1f,
            JumpSpeed = 10f,
            AirJumpSpeed = 10f,
            HeldJumpAcceleration = 40f,
            MaxHeldJumpTime = 0.15f,
            CoyoteTime = 0.15f,
            JumpBufferTime = 0.15f,
            AirJumps = 1,
            AirDashes = 1,
            ClimbTag = 0,
            JumpPadTag = 0,
            DashSpeed = 25f,
            DashDuration = 0.15f,
            DashCooldown = 0.5f,
            DashEndSpeed = 10f,
            WallRunMinSpeed = 4f,
            WallRunMaxTime = 1.5f,
            WallRunGravityFactor = 0.15f,
            WallRunVerticalDrag = 6f,
            WallReach = 0.35f,
            WallMaxUpDot = 0.3f,
            WallJumpOut = 8f,
            WallJumpUp = 10f,
            WallCooldown = 0.3f,
            LedgeHandHeight = 1.8f,
            LedgeAbove = 0.4f,
            LedgeBelow = 0.5f,
            LedgeReach = 0.35f,
            LedgeInset = 0.15f,
            LedgeMaxRiseSpeed = 3f,
            LedgeClimbSpeed = 4f,
            LedgeMinHang = 0.2f,
            ClimbSpeed = 3f,
            ClimbReach = 0.35f,
            ClimbJumpOut = 6f,
            ClimbJumpUp = 6f,
            SwimMaxSpeed = 4f,
            SwimSharpness = 4f,
            SwimUpSpeed = 3f,
            SwimDrag = 3f,
            Buoyancy = 1.6f,
            SubmergeDepth = 0.5f,
            SwimSurfaceDepth = 0.2f,
            SwimJumpSpeed = 9f,
            SwimJumpDepth = 0.6f,
            FlyMaxSpeed = 15f,
            FlySharpness = 8f,
            JumpPadSpeed = 20f,
            RopeRange = 10f,
            RopeAirAcceleration = 10f,
            RopeJumpSpeed = 6f,
            GlideFallSpeed = 2.5f,
            GlideSpeed = 9f,
            GlideSharpness = 2f,
            GlideTurnRate = 2.5f,
            GlideGravityFactor = 0.3f,
            GlideBrake = 10f,
            RollSpeed = 12f,
            RollDuration = 0.45f,
            RollCooldown = 0.8f,
            RollFriction = 8f,
            RollMaxSpeed = 25f,
            RollTurnRate = 2f,
            ShimmySpeed = 2f,
            ShimmyLead = 0.3f,
            ShimmyMinNormalDot = 0.7f,
            StandShape = CharacterConstants.None,
            CrouchShape = CharacterConstants.None
        };
    }

    public unsafe struct PlatformerEnv
    {
        public WaterVolume* Water;
        public GravityZone* Gravity;
        public JumpPad* Pads;
        public V3* Anchors;
        public RopeAnchor* BodyAnchors;
        public int WaterCount;
        public int GravityCount;
        public int PadCount;
        public int AnchorCount;
        public int BodyAnchorCount;

        public static PlatformerEnv From(in VolumeSet volumes, in Buf<JumpPad> pads, in Buf<V3> anchors, in Buf<RopeAnchor> bodyAnchors)
        {
            var e = From(volumes, pads, anchors);
            e.BodyAnchors = bodyAnchors.Ptr;
            e.BodyAnchorCount = bodyAnchors.Length;
            return e;
        }

        public static PlatformerEnv From(in VolumeSet volumes, in Buf<JumpPad> pads, in Buf<V3> anchors) => new PlatformerEnv
        {
            Water = volumes.Water.Ptr,
            WaterCount = volumes.Water.Length,
            Gravity = volumes.Gravity.Ptr,
            GravityCount = volumes.Gravity.Length,
            Pads = pads.Ptr,
            PadCount = pads.Length,
            Anchors = anchors.Ptr,
            AnchorCount = anchors.Length
        };
    }
}
