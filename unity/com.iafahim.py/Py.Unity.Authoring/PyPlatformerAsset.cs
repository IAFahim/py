#if PY_ENTITIES
using Py.Character;
using UnityEngine;

namespace Py.Unity
{
    [CreateAssetMenu(menuName = "py/Platformer", fileName = "py Platformer")]
    public sealed class PyPlatformerAsset : ScriptableObject
    {
        static PlatformerParams Defaults => PlatformerParams.Default;

        [Tooltip("Select the moves this character can use. The py Character asset controls its size, normal speed, jump, slope limit and gravity.")]
        public PlatformerAbilities Abilities = PlatformerAbilities.All;

        [Header("Jump timing (seconds)")]
        [Tooltip("How long Jump still works after walking off a ledge.")]
        [Min(0f)] public float CoyoteTime = Defaults.CoyoteTime;
        [Tooltip("How early a player can press Jump before landing.")]
        [Min(0f)] public float JumpBufferTime = Defaults.JumpBufferTime;
        [Min(0f)] public float MaxHeldJumpTime = Defaults.MaxHeldJumpTime;
        [Tooltip("Extra upward acceleration while Jump stays held.")]
        [Min(0f)] public float HeldJumpAcceleration = Defaults.HeldJumpAcceleration;
        public byte AirJumps = Defaults.AirJumps;
        [Min(0f)] public float AirJumpSpeed = Defaults.AirJumpSpeed;

        [Header("Crouch and roll")]
        [Tooltip("Height in metres. The short capsule fits between the character's diameter and standing height.")]
        [Min(0.01f)] public float CrouchHeight = 1.2f;
        [Min(0f)] public float CrouchMaxSpeed = Defaults.CrouchMaxSpeed;
        [Min(0f)] public float RollSpeed = Defaults.RollSpeed;
        [Min(0f)] public float RollDuration = Defaults.RollDuration;
        [Min(0f)] public float RollCooldown = Defaults.RollCooldown;

        [Header("Dash")]
        public byte AirDashes = Defaults.AirDashes;
        [Min(0f)] public float DashSpeed = Defaults.DashSpeed;
        [Min(0f)] public float DashDuration = Defaults.DashDuration;
        [Min(0f)] public float DashCooldown = Defaults.DashCooldown;

        [Header("Walls and ledges")]
        [Min(0f)] public float WallRunMinSpeed = Defaults.WallRunMinSpeed;
        [Min(0f)] public float WallRunMaxTime = Defaults.WallRunMaxTime;
        [Min(0f)] public float WallJumpUp = Defaults.WallJumpUp;
        [Min(0f)] public float WallJumpOut = Defaults.WallJumpOut;
        [Tooltip("Hand height above the feet in metres. Set this to suit the character's height.")]
        [Min(0f)] public float LedgeHandHeight = Defaults.LedgeHandHeight;
        [Min(0f)] public float LedgeReach = Defaults.LedgeReach;
        [Min(0f)] public float ShimmySpeed = Defaults.ShimmySpeed;
        [Tooltip("Move toward a py Body with Climbable enabled.")]
        [Min(0f)] public float ClimbSpeed = Defaults.ClimbSpeed;

        [Header("Air, water and ropes")]
        [Min(0f)] public float FlyMaxSpeed = Defaults.FlyMaxSpeed;
        [Min(0f)] public float GlideSpeed = Defaults.GlideSpeed;
        [Min(0f)] public float GlideFallSpeed = Defaults.GlideFallSpeed;
        [Min(0f)] public float SwimMaxSpeed = Defaults.SwimMaxSpeed;
        [Min(0f)] public float SwimUpSpeed = Defaults.SwimUpSpeed;
        [Tooltip("Press Interact in the air to catch a py Rope Anchor overhead within this distance in metres.")]
        [Min(0f)] public float RopeRange = Defaults.RopeRange;
        [Min(0f)] public float RopeJumpSpeed = Defaults.RopeJumpSpeed;
        [Tooltip("How quickly the character turns upright in a gravity zone. Zero turns instantly.")]
        [Min(0f)] public float UpSharpness = Defaults.UpSharpness;

        public PyPlatformerDefinition ToDefinition(in PyCharacterDefinition character, in PyCharacterControl control)
        {
            var p = Defaults;
            p.Abilities = Abilities;
            p.Radius = character.Radius;
            p.CenterHeight = character.Height * 0.5f;
            p.GroundMaxSpeed = control.Control.GroundMaxSpeed;
            p.GroundSharpness = control.Control.GroundedMovementSharpness;
            p.AirAcceleration = control.Control.AirAcceleration;
            p.AirMaxSpeed = control.Control.AirMaxSpeed;
            p.AirDrag = control.Control.AirDrag;
            p.JumpSpeed = control.Control.JumpSpeed;
            p.CoyoteTime = CoyoteTime;
            p.JumpBufferTime = JumpBufferTime;
            p.MaxHeldJumpTime = MaxHeldJumpTime;
            p.HeldJumpAcceleration = HeldJumpAcceleration;
            p.AirJumps = AirJumps;
            p.AirJumpSpeed = AirJumpSpeed;
            p.CrouchMaxSpeed = CrouchMaxSpeed;
            p.RollSpeed = RollSpeed;
            p.RollDuration = RollDuration;
            p.RollCooldown = RollCooldown;
            p.AirDashes = AirDashes;
            p.DashSpeed = DashSpeed;
            p.DashDuration = DashDuration;
            p.DashCooldown = DashCooldown;
            p.WallRunMinSpeed = WallRunMinSpeed;
            p.WallRunMaxTime = WallRunMaxTime;
            p.WallJumpUp = WallJumpUp;
            p.WallJumpOut = WallJumpOut;
            p.LedgeHandHeight = LedgeHandHeight;
            p.LedgeReach = LedgeReach;
            p.ShimmySpeed = ShimmySpeed;
            p.ClimbTag = PyBodyAsset.ClimbTag;
            p.ClimbSpeed = ClimbSpeed;
            p.FlyMaxSpeed = FlyMaxSpeed;
            p.GlideSpeed = GlideSpeed;
            p.GlideFallSpeed = GlideFallSpeed;
            p.SwimMaxSpeed = SwimMaxSpeed;
            p.SwimUpSpeed = SwimUpSpeed;
            p.RopeRange = RopeRange;
            p.RopeJumpSpeed = RopeJumpSpeed;
            p.UpSharpness = UpSharpness;
            return new PyPlatformerDefinition
            {
                Settings = p,
                CrouchHeight = M.Clamp(CrouchHeight, 2f * character.Radius, character.Height)
            };
        }
    }
}
#endif
