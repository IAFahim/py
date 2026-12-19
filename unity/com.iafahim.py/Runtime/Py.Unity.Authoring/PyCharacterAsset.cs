#if PY_ENTITIES
using Py.Character;
using UnityEngine;

namespace Py.Unity
{
    [CreateAssetMenu(menuName = "py/Character", fileName = "py Character")]
    public sealed class PyCharacterAsset : ScriptableObject
    {
        static CharacterProperties DefaultProperties => CharacterProperties.Default;
        static BasicControlParams DefaultControl => BasicControlParams.Default;
        static StepParams DefaultSteps => StepParams.Default;

        [Header("Body (the capsule stands on the object's pivot)")]
        [Tooltip("Capsule radius in metres.")]
        [Min(0.01f)] public float Radius = 0.5f;
        [Tooltip("Capsule height in metres from the feet to the top of the head.")]
        [Min(0.02f)] public float Height = 2f;
        [Tooltip("Mass in kg, used when the character and dynamic bodies push each other.")]
        [Min(0.001f)] public float Mass = DefaultProperties.Mass;
        [Tooltip("On: the character pushes dynamic bodies and is pushed by them. Off: it treats them as walls.")]
        public bool PushesDynamicBodies = DefaultProperties.SimulateDynamicBody;

        [Header("On the ground")]
        [Tooltip("Top speed in metres per second at full stick.")]
        [Min(0f)] public float GroundMaxSpeed = DefaultControl.GroundMaxSpeed;
        [Tooltip("How fast the velocity turns into the stick's target, per second. Higher feels snappier.")]
        [Min(0f)] public float GroundSharpness = DefaultControl.GroundedMovementSharpness;
        [Tooltip("Steepest slope it stands on, in degrees. Steeper ground counts as a wall.")]
        [Range(0f, 89f)] public float MaxSlopeDegrees = 60f;
        [Tooltip("Keep the feet on the ground over small bumps and down slopes.")]
        public bool SnapToGround = DefaultProperties.SnapToGround;
        [Tooltip("How far down it looks for ground to snap to, in metres.")]
        [Min(0f)] public float GroundSnappingDistance = DefaultProperties.GroundSnappingDistance;
        [Tooltip("Walk up steps instead of stopping at them.")]
        public bool StepHandling = DefaultSteps.StepHandling;
        [Tooltip("Highest step it walks up, in metres.")]
        [Min(0f)] public float MaxStepHeight = DefaultSteps.MaxStepHeight;

        [Header("In the air")]
        [Tooltip("Speed it jumps off the ground with, in metres per second.")]
        [Min(0f)] public float JumpSpeed = DefaultControl.JumpSpeed;
        [Tooltip("Steering in the air, in metres per second squared at full stick.")]
        [Min(0f)] public float AirAcceleration = DefaultControl.AirAcceleration;
        [Tooltip("Top sideways speed it steers to in the air, in metres per second.")]
        [Min(0f)] public float AirMaxSpeed = DefaultControl.AirMaxSpeed;
        [Tooltip("Air drag per second. 0 keeps all speed.")]
        [Min(0f)] public float AirDrag = DefaultControl.AirDrag;
        [Tooltip("The character's own gravity in metres per second squared. It does not use the World's gravity, so jumps can feel snappier.")]
        public Vector3 Gravity = PyAuthoringMath.ToVector(DefaultRules.Create().GravityVector);

        [Header("Collision layers")]
        [Tooltip("The layers the character is on.")]
        public LayerMask BelongsTo = -1;
        [Tooltip("The layers it collides with.")]
        public LayerMask CollidesWith = -1;

        public PyCharacterDefinition ToDefinition()
        {
            var properties = DefaultProperties;
            properties.Mass = Mass;
            properties.SimulateDynamicBody = PushesDynamicBodies;
            properties.MaxGroundedSlopeDotProduct = CharacterProperties.SlopeDot(MaxSlopeDegrees);
            properties.SnapToGround = SnapToGround;
            properties.GroundSnappingDistance = GroundSnappingDistance;
            return new PyCharacterDefinition
            {
                Properties = properties,
                Filter = PyAuthoringMath.ToFilter(BelongsTo, CollidesWith),
                Radius = Radius,
                Height = Height < 2f * Radius ? 2f * Radius : Height
            };
        }

        public PyCharacterControl ToControl()
        {
            var control = DefaultControl;
            control.GroundMaxSpeed = GroundMaxSpeed;
            control.GroundedMovementSharpness = GroundSharpness;
            control.JumpSpeed = JumpSpeed;
            control.AirAcceleration = AirAcceleration;
            control.AirMaxSpeed = AirMaxSpeed;
            control.AirDrag = AirDrag;
            var steps = DefaultSteps;
            steps.StepHandling = StepHandling;
            steps.MaxStepHeight = MaxStepHeight;
            return new PyCharacterControl { Control = control, Steps = steps, Gravity = PyAuthoringMath.ToPy(Gravity) };
        }
    }
}
#endif
