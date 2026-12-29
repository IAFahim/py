using System;

namespace Py.Character
{
    public static class CharacterConstants
    {
        public const float CollisionOffset = 0.01f;
        public const float MinVelocityLengthSqForGroundingIgnoreCheck = 0.0001f;
        public const float DotProductSimilarityEpsilon = 0.001f;
        public const float DefaultReverseProjectionMaxLengthRatio = 10f;
        public const float GroundedHitDistanceTolerance = 0.06f;
        public const float GroundedHitDistanceToleranceSq = GroundedHitDistanceTolerance * GroundedHitDistanceTolerance;
        public const float StepGroundingDetectionHorizontalOffset = 0.01f;
        public const float MinVelocityDotRatioWithGroundingUpForSteppingUpHits = -0.85f;
        public const float MinDotRatioForVerticalDecollision = 0.1f;
        public const float DefaultGroundProbeLength = 0.03f;
        public const float MinStepForwardProbe = 0.03f;
        public const float Epsilon = 1.1920929e-7f;
        public const float SamePlaneDot = 0.999f;
        public const int None = -1;
    }

    public enum GroundingEvaluation : byte
    {
        Default,
        GroundProbing,
        OverlapDecollision,
        InitialOverlaps,
        MovementHit,
        StepUpHit
    }

    public enum HitState : byte
    {
        Enter,
        Stay,
        Exit
    }

    [Serializable]
    public struct CharacterProperties
    {
        public bool EvaluateGrounding;
        public bool SnapToGround;
        public float GroundSnappingDistance;
        public bool EnhancedGroundPrecision;
        public float MaxGroundedSlopeDotProduct;
        public bool DetectMovementCollisions;
        public bool DecollideFromOverlaps;
        public bool ProjectVelocityOnInitialOverlaps;
        public byte MaxContinuousCollisionsIterations;
        public byte MaxOverlapDecollisionIterations;
        public bool DiscardMovementWhenExceedMaxIterations;
        public bool KillVelocityWhenExceedMaxIterations;
        public bool DetectObstructionsForParentBodyMovement;
        public bool SimulateDynamicBody;
        public float Mass;

        public static CharacterProperties Default => new CharacterProperties
        {
            EvaluateGrounding = true,
            SnapToGround = true,
            GroundSnappingDistance = 0.5f,
            EnhancedGroundPrecision = false,
            MaxGroundedSlopeDotProduct = 0.5f,
            DetectMovementCollisions = true,
            DecollideFromOverlaps = true,
            ProjectVelocityOnInitialOverlaps = false,
            MaxContinuousCollisionsIterations = 8,
            MaxOverlapDecollisionIterations = 2,
            DiscardMovementWhenExceedMaxIterations = true,
            KillVelocityWhenExceedMaxIterations = true,
            DetectObstructionsForParentBodyMovement = false,
            SimulateDynamicBody = true,
            Mass = 1f
        };

        public readonly bool ShouldIgnoreDynamicBodies => !SimulateDynamicBody;

        public static float SlopeDot(float maxSlopeDegrees) => M.Cos(maxSlopeDegrees * M.DegToRad);

        public void SetCollisionDetectionActive(bool active)
        {
            EvaluateGrounding = active;
            DetectMovementCollisions = active;
            DecollideFromOverlaps = active;
        }
    }

    [Serializable]
    public struct CharacterRest
    {
        public bool Enabled;
        public float Speed;
        public float Margin;
        public int Frames;

        public static CharacterRest Default => new CharacterRest { Speed = 0.1f, Margin = 0.25f, Frames = 4 };
    }

    [Serializable]
    public struct CharacterLod
    {
        public byte Every;
        public byte Target;
        public byte Waited;

        public readonly int Interval => Every > 1 ? Every : 1;
    }

    [Serializable]
    public struct CharacterRestState
    {
        public Pose Pose;
        public ulong Stamp;
        public int Frames;
    }

    [Serializable]
    public struct StepParams
    {
        public bool StepHandling;
        public float MaxStepHeight;
        public float ExtraStepChecksDistance;
        public float CharacterWidthForStepGroundingCheck;
        public bool PreventGroundingWhenMovingTowardsNoGrounding;
        public bool HasMaxDownwardSlopeChangeAngle;
        public float MaxDownwardSlopeChangeAngle;
        public bool ConstrainVelocityToGroundPlane;

        public static StepParams Default => new StepParams
        {
            StepHandling = false,
            MaxStepHeight = 0.5f,
            ExtraStepChecksDistance = 0.1f,
            CharacterWidthForStepGroundingCheck = 1f,
            PreventGroundingWhenMovingTowardsNoGrounding = true,
            HasMaxDownwardSlopeChangeAngle = false,
            MaxDownwardSlopeChangeAngle = 90f,
            ConstrainVelocityToGroundPlane = true
        };
    }

    [Serializable]
    public struct BasicHit
    {
        public int Body;
        public int SubKey;
        public V3 Position;
        public V3 Normal;
        public ushort Material;

        public static BasicHit None => new BasicHit { Body = CharacterConstants.None };

        public readonly bool IsValid => Body >= 0;

        public static BasicHit From(in CastHit h) => new BasicHit { Body = h.Body, SubKey = h.SubKey, Position = h.Position, Normal = h.Normal, Material = h.Material };
        public static BasicHit From(in DistanceHit h) => new BasicHit { Body = h.Body, SubKey = h.SubKey, Position = h.Position, Normal = h.Normal, Material = h.Material };
        public static BasicHit From(in RayHit h) => new BasicHit { Body = h.Body, SubKey = h.SubKey, Position = h.Position, Normal = h.Normal, Material = h.Material };
    }

    [Serializable]
    public struct CharacterHit
    {
        public BasicHit Hit;
        public bool WasCharacterGroundedOnHitEnter;
        public bool IsGroundedOnHit;
        public V3 CharacterVelocityBeforeHit;
        public V3 CharacterVelocityAfterHit;

        public static CharacterHit Create(in BasicHit hit, bool wasGroundedOnEnter, bool groundedOnHit, V3 before)
        {
            CharacterHit c;
            c.Hit = hit;
            c.WasCharacterGroundedOnHitEnter = wasGroundedOnEnter;
            c.IsGroundedOnHit = groundedOnHit;
            c.CharacterVelocityBeforeHit = before;
            c.CharacterVelocityAfterHit = before;
            return c;
        }
    }

    [Serializable]
    public struct ProjectionHit
    {
        public BasicHit Hit;
        public bool IsGroundedOnHit;

        public static ProjectionHit Create(in BasicHit hit, bool grounded)
        {
            ProjectionHit p;
            p.Hit = hit;
            p.IsGroundedOnHit = grounded;
            return p;
        }
    }

    [Serializable]
    public struct StatefulHit
    {
        public HitState State;
        public CharacterHit Hit;
    }

    [Serializable]
    public struct DeferredImpulse
    {
        public int Body;
        public V3 LinearVelocityChange;
        public V3 AngularVelocityChange;
        public V3 Displacement;
    }

    [Serializable]
    public struct DeferredRange
    {
        public int Context;
        public int Start;
        public int Count;
    }

    [Serializable]
    public struct StoredCharacterData
    {
        public bool SimulateDynamicBody;
        public float Mass;
        public V3 RelativeVelocity;
        public V3 ParentVelocity;
    }

    [Serializable]
    public struct TrackedTransform
    {
        public Pose Previous;
        public Pose Current;

        public static TrackedTransform At(Pose p) => new TrackedTransform { Previous = p, Current = p };

        public readonly V3 PointDisplacement(V3 p) => Current.Apply(Previous.InverseApply(p)) - p;

        public readonly V3 PointVelocity(V3 p, float dt) => dt > 0f ? PointDisplacement(p) / dt : default;
    }

    [Serializable]
    public struct CharacterState
    {
        public Pose Pose;
        public V3 RelativeVelocity;
        public V3 ParentVelocity;
        public V3 ParentLocalAnchorPoint;
        public V3 ExternalAcceleration;
        public V3 GroundingUp;
        public BasicHit GroundHit;
        public Q RotationFromParent;
        public int Parent;
        public int PreviousParent;
        public float LastDt;
        public bool IsGrounded;
        public bool WasGroundedBeforeCharacterUpdate;

        public static CharacterState At(Pose pose) => new CharacterState
        {
            Pose = pose,
            GroundingUp = V3.Up,
            GroundHit = BasicHit.None,
            RotationFromParent = Q.Identity,
            Parent = CharacterConstants.None,
            PreviousParent = CharacterConstants.None
        };

        public readonly bool HasBecomeGrounded => !WasGroundedBeforeCharacterUpdate && IsGrounded;
        public readonly bool HasBecomeUngrounded => WasGroundedBeforeCharacterUpdate && !IsGrounded;
        public readonly V3 Velocity => RelativeVelocity + ParentVelocity;
    }

    [Serializable]
    public struct BodyVelocity
    {
        public V3 Linear;
        public V3 Angular;
    }

    [Serializable]
    public struct BodyMass
    {
        public Pose Frame;
        public V3 InvInertia;
        public float InvMass;

        public static BodyMass Character(bool simulateDynamic, float mass) => new BodyMass
        {
            Frame = Pose.Identity,
            InvMass = simulateDynamic && mass > 0f ? 1f / mass : 0f
        };
    }
}
