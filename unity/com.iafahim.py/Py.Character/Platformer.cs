namespace Py.Character
{
    public static unsafe class Platformer
    {
        const float Gap = 0.02f;

        static float Abs(float x) => x < 0f ? -x : x;

        public static V3 GravityAt(in PlatformerEnv env, V3 point, in Filter filter, V3 baseGravity)
        {
            var g = baseGravity;
            var add = default(V3);
            bool replaced = false;
            for (int k = 0; k < env.GravityCount; k++)
            {
                ref var z = ref env.Gravity[k];
                if (!Filter.IsEnabled(z.Filter, filter) || !Zone(z, point, out var gz)) continue;
                if (z.Additive != 0) add += gz;
                else if (!replaced)
                {
                    g = gz;
                    replaced = true;
                }
            }
            return g + add;
        }

        public static bool WaterDepth(in PlatformerEnv env, V3 point, in Filter filter, out float depth)
        {
            depth = 0f;
            bool found = false;
            for (int k = 0; k < env.WaterCount; k++)
            {
                ref var w = ref env.Water[k];
                if (!w.Region.Contains(point) || !Filter.IsEnabled(w.Filter, filter)) continue;
                float d = w.Surface - M.Dot(w.Up, point);
                if (!found || d > depth)
                {
                    depth = d;
                    found = true;
                }
            }
            return found && depth > 0f;
        }

        static bool Zone(in GravityZone z, V3 p, out V3 g)
        {
            if (z.Kind == GravityKind.Directional)
            {
                g = z.Gravity;
                return z.Region.Contains(p);
            }
            var d = z.Center - p;
            float d2 = M.LengthSq(d);
            g = default;
            if (d2 > z.Radius * z.Radius) return false;
            if (d2 <= 1e-12f) return true;
            float dist = M.Length(d);
            float s;
            if (z.Falloff == Falloff.Linear) s = dist <= z.InnerRadius ? 1f : M.Max(0f, 1f - (dist - z.InnerRadius) / M.Max(z.Radius - z.InnerRadius, 1e-6f));
            else if (z.Falloff == Falloff.InverseSquare)
            {
                float r0 = M.Max(z.InnerRadius, 1e-3f);
                s = dist < r0 ? dist / r0 : r0 * r0 / d2;
            }
            else s = 1f;
            g = d * (z.Strength * s / dist);
            return true;
        }

        public static void Prepare(ref CharacterStep s, ref PlatformerState st, in PlatformerParams p, in PlatformerEnv env, V3 baseGravity)
        {
            ref var b = ref *s.State;
            if (M.LengthSq(st.Up) <= 0f) st.Up = b.Pose.rot * V3.Up;
            var g = GravityAt(env, b.Pose.pos + st.Up * p.CenterHeight, s.SelfFilter, baseGravity);
            st.Gravity = g;
            float gl = M.LengthSq(g);
            if (gl > 1e-12f) st.Up = g * (-1f / M.Length(g));
            var up = st.Up;
            var cur = b.Pose.rot * V3.Up;
            if (M.Dot(cur, up) < 0.9999999f)
            {
                var target = M.Normalize(M.FromTo(M.Normalize(cur), up) * b.Pose.rot);
                b.Pose.rot = p.UpSharpness > 0f ? M.Normalize(M.Slerp(b.Pose.rot, target, CharacterMath.GetSharpnessInterpolant(p.UpSharpness, s.Dt))) : target;
            }
            b.GroundingUp = up;
            s.Props->EvaluateGrounding = Grounds(st.Mode);
        }

        static bool Grounds(PlatformerMode m) => m == PlatformerMode.Ground || m == PlatformerMode.Air || m == PlatformerMode.Crouch || m == PlatformerMode.Dash || m == PlatformerMode.WallRun || m == PlatformerMode.Rope || m == PlatformerMode.Glide || m == PlatformerMode.Roll;

        static bool Free(PlatformerMode m) => m == PlatformerMode.Ground || m == PlatformerMode.Air || m == PlatformerMode.Crouch || m == PlatformerMode.Glide;

        static bool Hangs(PlatformerMode m) => m == PlatformerMode.LedgeHang || m == PlatformerMode.LedgeClimb || m == PlatformerMode.Rope;

        public static void Update<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, in PlatformerInput input, in PlatformerParams p, in PlatformerEnv env) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            var held = input.Buttons;
            var pressed = held & ~st.Held;
            st.Held = held;
            var move = M.ClampLength(input.Move, 1f);
            var planar = M.ClampLength(M.ProjectOnPlane(move, up), 1f);

            st.ModeTime += dt;
            if (b.IsGrounded)
            {
                st.Coyote = 0f;
                st.AirJumps = p.AirJumps;
                st.AirDashes = p.AirDashes;
                st.Flags &= ~(PlatformerFlags.Jumping | PlatformerFlags.Launched);
            }
            else st.Coyote += dt;
            st.JumpBuffer = (pressed & PlatformerButtons.Jump) != 0 ? p.JumpBufferTime : M.Max(0f, st.JumpBuffer - dt);
            st.DashCooldown = M.Max(0f, st.DashCooldown - dt);
            st.WallCooldown = M.Max(0f, st.WallCooldown - dt);
            st.RollCooldown = M.Max(0f, st.RollCooldown - dt);
            if ((st.Flags & PlatformerFlags.Launched) != 0 && M.Dot(b.RelativeVelocity, up) <= 0f) st.Flags &= ~PlatformerFlags.Launched;

            var can = p.Abilities;
            float depth = 0f;
            bool water = (can & PlatformerAbilities.Swim) != 0 && WaterDepth(env, b.Pose.pos + up * p.CenterHeight, s.SelfFilter, out depth) && (st.Flags & PlatformerFlags.Launched) == 0;
            if (water) st.Flags |= PlatformerFlags.InWater;
            else st.Flags &= ~PlatformerFlags.InWater;

            var mode = st.Mode;
            var anchorVelocity = default(V3);
            if (st.Anchored && !FollowAnchor(ref world, ref st, dt, out anchorVelocity)) mode = PlatformerMode.Air;
            if ((pressed & PlatformerButtons.Fly) != 0 && ((can & PlatformerAbilities.Fly) != 0 || mode == PlatformerMode.Fly)) mode = mode == PlatformerMode.Fly ? PlatformerMode.Air : PlatformerMode.Fly;
            if (mode != PlatformerMode.Fly && mode != PlatformerMode.LedgeClimb)
            {
                if (water) mode = PlatformerMode.Swim;
                else if (mode == PlatformerMode.Swim) mode = PlatformerMode.Air;
            }
            if (mode == PlatformerMode.Dash && st.DashTime <= 0f)
            {
                b.RelativeVelocity = M.ClampLength(M.ProjectOnPlane(b.RelativeVelocity, up), p.DashEndSpeed);
                mode = PlatformerMode.Air;
            }
            if (mode == PlatformerMode.Rope && b.IsGrounded) mode = PlatformerMode.Ground;
            if (Free(mode))
            {
                mode = b.IsGrounded ? (st.Crouched ? PlatformerMode.Crouch : PlatformerMode.Ground) : PlatformerMode.Air;
                if ((pressed & PlatformerButtons.Dash) != 0 && (can & PlatformerAbilities.Dash) != 0 && st.DashCooldown <= 0f && (b.IsGrounded || st.AirDashes > 0))
                {
                    StartDash(ref b, ref st, planar, p);
                    mode = PlatformerMode.Dash;
                }
                else if ((pressed & PlatformerButtons.Roll) != 0 && (can & PlatformerAbilities.Roll) != 0 && b.IsGrounded && st.RollCooldown <= 0f)
                {
                    StartRoll(ref b, ref st, planar, p);
                    mode = PlatformerMode.Roll;
                }
                else if ((pressed & PlatformerButtons.Interact) != 0 && (can & PlatformerAbilities.Rope) != 0 && !b.IsGrounded && FindAnchor(ref world, env, b.Pose.pos + up * p.CenterHeight, up, p.RopeRange, out var anchor, out int anchorBody, out var local))
                {
                    st.Anchor = anchor;
                    st.RopeLength = M.Length(anchor - (b.Pose.pos + up * p.CenterHeight));
                    AnchorTo(ref st, anchorBody, local, default);
                    mode = PlatformerMode.Rope;
                }
                else if ((can & PlatformerAbilities.Climb) != 0 && st.WallCooldown <= 0f && FindClimb(ref rules, ref world, ref s, up, planar, p, out var cn))
                {
                    st.Normal = cn;
                    mode = PlatformerMode.Climb;
                }
                else if ((can & PlatformerAbilities.LedgeGrab) != 0 && !b.IsGrounded && st.WallCooldown <= 0f && FindLedge(ref rules, ref world, ref s, up, planar, p, out var top, out var ln, out int lb))
                {
                    SetAnchor(ref world, ref st, top, ln, lb);
                    mode = PlatformerMode.LedgeHang;
                }
                else if ((can & PlatformerAbilities.WallRun) != 0 && !b.IsGrounded && st.WallCooldown <= 0f && FindWall(ref rules, ref world, ref s, up, planar, p, out var wn))
                {
                    st.Normal = wn;
                    mode = PlatformerMode.WallRun;
                }
                if (mode == PlatformerMode.Air && (can & PlatformerAbilities.Glide) != 0 && (held & PlatformerButtons.Jump) != 0 && (st.Mode == PlatformerMode.Glide || ((pressed & PlatformerButtons.Jump) == 0 && M.Dot(b.RelativeVelocity, up) <= 0f)))
                {
                    if (st.Mode != PlatformerMode.Glide) StartGlide(ref b, ref st, up);
                    mode = PlatformerMode.Glide;
                }
            }
            SetMode(ref st, mode);

            var face = default(V3);
            switch (st.Mode)
            {
                case PlatformerMode.Dash:
                    Dash(ref b, ref st, up, p, dt);
                    face = st.Normal;
                    break;
                case PlatformerMode.WallRun:
                    WallRun(ref rules, ref world, ref s, ref st, pressed, planar, p, env);
                    face = M.ProjectOnPlane(b.RelativeVelocity, up);
                    break;
                case PlatformerMode.LedgeHang:
                    Hang(ref rules, ref world, ref s, ref st, pressed, planar, anchorVelocity, p);
                    face = -st.Normal;
                    break;
                case PlatformerMode.LedgeClimb:
                    LedgeClimb(ref b, ref st, up, p, dt, anchorVelocity);
                    face = -st.Normal;
                    break;
                case PlatformerMode.Climb:
                    Climb(ref rules, ref world, ref s, ref st, pressed, move, p, env);
                    face = -st.Normal;
                    break;
                case PlatformerMode.Swim:
                    Swim(ref b, ref st, up, held, pressed, move, planar, depth, p, dt);
                    face = planar;
                    break;
                case PlatformerMode.Fly:
                    Fly(ref b, up, held, move, p, dt);
                    face = planar;
                    break;
                case PlatformerMode.Rope:
                    Rope(ref world, ref s, ref st, pressed, planar, p);
                    face = planar;
                    break;
                case PlatformerMode.Glide:
                    Glide(ref b, ref st, up, planar, p, dt);
                    face = st.Normal;
                    break;
                case PlatformerMode.Roll:
                    Roll(ref rules, ref world, ref s, ref st, held, pressed, planar, p, env);
                    face = M.ProjectOnPlane(b.RelativeVelocity, up);
                    break;
                default:
                    Locomotion(ref rules, ref world, ref s, ref st, held, pressed, planar, p, env);
                    face = planar;
                    break;
            }
            var look = M.ProjectOnPlane(input.Look, up);
            if (M.LengthSq(look) > 1e-6f && st.Mode != PlatformerMode.WallRun && st.Mode != PlatformerMode.Climb && st.Mode != PlatformerMode.LedgeHang && st.Mode != PlatformerMode.LedgeClimb && st.Mode != PlatformerMode.Glide && st.Mode != PlatformerMode.Roll) face = look;
            if (st.Anchored && !Hangs(st.Mode)) AnchorTo(ref st, CharacterConstants.None, default, default);
            face = M.ProjectOnPlane(face, up);
            if (M.LengthSq(face) > 1e-6f) CharacterControl.SlerpRotationTowardsDirectionAroundUp(ref b.Pose.rot, dt, face, up, p.RotationSharpness);
        }

        static void SetMode(ref PlatformerState st, PlatformerMode mode)
        {
            if (st.Mode == mode) return;
            st.Mode = mode;
            st.ModeTime = 0f;
        }

        static void Jump(ref CharacterState b, ref PlatformerState st, V3 up, float speed)
        {
            CharacterControl.StandardJump(ref b, up * speed, true, up);
            st.JumpBuffer = 0f;
            st.Coyote = 1e6f;
            st.HeldJump = 0f;
            st.Flags |= PlatformerFlags.Jumping;
            SetMode(ref st, PlatformerMode.Air);
        }

        static void Launch(ref CharacterState b, ref PlatformerState st, V3 velocity)
        {
            var dir = M.NormalizeSafe(velocity);
            b.IsGrounded = false;
            b.GroundHit = BasicHit.None;
            b.RelativeVelocity = M.ProjectOnPlane(b.RelativeVelocity, dir) + velocity;
            st.JumpBuffer = 0f;
            st.Coyote = 1e6f;
            st.Flags &= ~PlatformerFlags.Jumping;
            SetMode(ref st, PlatformerMode.Air);
        }

        static bool HasTag(ref CharacterStep s, ushort material, byte tag)
        {
            if (tag == 0) return false;
            return material < s.MaterialCount && BodyMath.HasPhysicsTag(s.Materials[material].CustomTags, tag);
        }

        static void Locomotion<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons held, PlatformerButtons pressed, V3 planar, in PlatformerParams p, in PlatformerEnv env) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            bool crouch = (held & PlatformerButtons.Crouch) != 0 && (p.Abilities & PlatformerAbilities.Crouch) != 0;
            if (crouch && b.IsGrounded) st.Flags |= PlatformerFlags.Crouched;
            else if (!crouch && st.Crouched && CanStand(ref rules, ref world, ref s, up, p)) st.Flags &= ~PlatformerFlags.Crouched;

            if (b.IsGrounded)
            {
                float speed = st.Crouched ? p.CrouchMaxSpeed : p.GroundMaxSpeed;
                CharacterControl.StandardGroundMoveInterpolated(ref b.RelativeVelocity, planar * speed, p.GroundSharpness, dt, up, b.GroundHit.Normal);
                SetMode(ref st, st.Crouched ? PlatformerMode.Crouch : PlatformerMode.Ground);
            }
            else
            {
                var accel = planar * p.AirAcceleration;
                if (M.LengthSq(accel) > 0f)
                {
                    var before = b.RelativeVelocity;
                    CharacterControl.StandardAirMove(ref b.RelativeVelocity, accel, p.AirMaxSpeed, up, dt, false);
                    if (CharacterControl.MovementWouldHitNonGroundedObstruction(ref rules, ref world, ref s, b.RelativeVelocity * dt, out _)) b.RelativeVelocity = before;
                }
                if ((st.Flags & PlatformerFlags.Jumping) != 0 && (held & PlatformerButtons.Jump) != 0 && st.HeldJump < p.MaxHeldJumpTime)
                {
                    b.RelativeVelocity += up * (p.HeldJumpAcceleration * dt);
                    st.HeldJump += dt;
                }
                else st.Flags &= ~PlatformerFlags.Jumping;
                b.RelativeVelocity += st.Gravity * dt;
                CharacterControl.ApplyDragToVelocity(ref b.RelativeVelocity, dt, p.AirDrag);
            }

            if ((st.JumpBuffer > 0f || (p.JumpBufferTime == 0f && (pressed & PlatformerButtons.Jump) != 0)) && (b.IsGrounded || st.Coyote <= p.CoyoteTime)) Jump(ref b, ref st, up, p.JumpSpeed);
            else if ((pressed & PlatformerButtons.Jump) != 0 && !b.IsGrounded && st.AirJumps > 0 && (p.Abilities & PlatformerAbilities.AirJump) != 0)
            {
                st.AirJumps--;
                Jump(ref b, ref st, up, p.AirJumpSpeed);
            }

            if ((p.Abilities & PlatformerAbilities.JumpPad) == 0) return;
            if (b.IsGrounded && b.GroundHit.IsValid && HasTag(ref s, b.GroundHit.Material, p.JumpPadTag))
                Launch(ref b, ref st, up * p.JumpPadSpeed);
            for (int k = 0; k < env.PadCount; k++)
            {
                ref var pad = ref env.Pads[k];
                if (!pad.Region.Contains(b.Pose.pos)) continue;
                float sp = M.Length(pad.Velocity);
                if (sp <= 0f || M.Dot(b.RelativeVelocity, pad.Velocity) >= 0.5f * sp * sp) continue;
                Launch(ref b, ref st, pad.Velocity);
                break;
            }
        }

        static bool CanStand<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 up, in PlatformerParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            if (p.StandShape < 0) return true;
            ref var b = ref *s.State;
            var input = new DistanceInput(p.StandShape, new Pose(b.Pose.rot, b.Pose.pos + up * Gap), 0f, s.SelfFilter, s.Self);
            var c = new AllCollector<DistanceHit>(0f, s.Context->DistanceHits);
            world.DistanceAll(ref s, input, ref c);
            s.Context->DistanceHits = c.Hits;
            for (int i = 0; i < c.Hits.Length; i++)
            {
                ref var h = ref c.Hits.Ptr[i];
                if (h.Body == s.Self || h.Distance > 0f) continue;
                if (rules.CanCollideWithHit(ref s, BasicHit.From(h))) return false;
            }
            return true;
        }

        static void StartDash(ref CharacterState b, ref PlatformerState st, V3 planar, in PlatformerParams p)
        {
            var up = st.Up;
            var dir = M.LengthSq(planar) > 1e-6f ? M.Normalize(planar) : M.NormalizeSafe(M.ProjectOnPlane(b.Pose.rot * V3.Forward, up), V3.Forward);
            st.Normal = dir;
            st.DashTime = p.DashDuration;
            st.DashCooldown = p.DashCooldown;
            if (!b.IsGrounded && st.AirDashes > 0) st.AirDashes--;
            st.Flags &= ~PlatformerFlags.Jumping;
        }

        static void Dash(ref CharacterState b, ref PlatformerState st, V3 up, in PlatformerParams p, float dt)
        {
            var dir = st.Normal;
            if (b.IsGrounded) dir = M.NormalizeSafe(CharacterMath.ReorientVectorOnPlaneAlongDirection(dir, b.GroundHit.Normal, up), dir);
            float f = dt > 0f ? M.Min(1f, st.DashTime / dt) : 1f;
            b.RelativeVelocity = dir * (p.DashSpeed * f);
            st.DashTime -= dt;
        }

        static bool Wall(V3 n, V3 up, in PlatformerParams p) => Abs(M.Dot(n, up)) < p.WallMaxUpDot;

        static bool FindWall<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 up, V3 planar, in PlatformerParams p, out V3 normal) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            normal = default;
            ref var b = ref *s.State;
            var hv = M.ProjectOnPlane(b.RelativeVelocity, up);
            float sp = M.Length(hv);
            if (sp < p.WallRunMinSpeed || M.LengthSq(planar) < 0.01f) return false;
            var fwd = hv * (1f / sp);
            var right = M.NormalizeSafe(M.Cross(up, fwd));
            var centre = b.Pose.pos + up * p.CenterHeight;
            float len = p.Radius + p.WallReach;
            bool found = false;
            float best = 0f;
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, centre, right, len, out var h, out float d) && Wall(h.Normal, up, p) && !HasTag(ref s, h.Material, p.ClimbTag))
            {
                found = true;
                best = d;
                normal = h.Normal;
            }
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, centre, -right, len, out h, out d) && Wall(h.Normal, up, p) && !HasTag(ref s, h.Material, p.ClimbTag) && (!found || d < best))
            {
                found = true;
                normal = h.Normal;
            }
            if (found) normal = M.NormalizeSafe(M.ProjectOnPlane(normal, up), normal);
            return found;
        }

        static void WallRun<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons pressed, V3 planar, in PlatformerParams p, in PlatformerEnv env) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            var centre = b.Pose.pos + up * p.CenterHeight;
            bool wall = CharacterQueries.RaycastClosest(ref rules, ref world, ref s, centre, -st.Normal, p.Radius + p.WallReach + 0.1f, out var h, out float d) && Wall(h.Normal, up, p);
            if (b.IsGrounded || !wall || st.ModeTime > p.WallRunMaxTime)
            {
                if (!b.IsGrounded) st.WallCooldown = p.WallCooldown;
                SetMode(ref st, b.IsGrounded ? PlatformerMode.Ground : PlatformerMode.Air);
                Locomotion(ref rules, ref world, ref s, ref st, st.Held, pressed, planar, p, env);
                return;
            }
            var n = M.NormalizeSafe(M.ProjectOnPlane(h.Normal, up), st.Normal);
            st.Normal = n;
            var v = b.RelativeVelocity;
            v -= n * M.Dot(v, n);
            float vu = M.Dot(v, up);
            var vh = v - up * vu;
            if ((pressed & PlatformerButtons.Jump) != 0)
            {
                b.RelativeVelocity = vh + n * p.WallJumpOut + up * p.WallJumpUp;
                st.WallCooldown = p.WallCooldown;
                st.Coyote = 1e6f;
                st.JumpBuffer = 0f;
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            vu = vu / (1f + p.WallRunVerticalDrag * dt) + M.Dot(st.Gravity, up) * (p.WallRunGravityFactor * dt);
            float gap = d - p.Radius - Gap;
            float stick = dt > 0f ? M.Clamp(gap / dt, -2f, 2f) : 0f;
            b.RelativeVelocity = vh + up * vu - n * stick;
        }

        static bool FindLedge<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 up, V3 planar, in PlatformerParams p, out V3 top, out V3 normal, out int body) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            top = default;
            normal = default;
            body = CharacterConstants.None;
            ref var b = ref *s.State;
            if (M.LengthSq(planar) < 0.01f || M.Dot(b.RelativeVelocity, up) > p.LedgeMaxRiseSpeed) return false;
            return DetectLedge(ref rules, ref world, ref s, b.Pose.pos, M.Normalize(planar), up, p, out top, out normal, out body);
        }

        public static bool DetectLedge<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 basePos, V3 dir, V3 up, in PlatformerParams p, out V3 top, out V3 normal, out int body) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            top = default;
            normal = default;
            body = CharacterConstants.None;
            float reach = p.Radius + p.LedgeReach;
            if (!CharacterQueries.RaycastClosest(ref rules, ref world, ref s, basePos + up * (p.LedgeHandHeight - p.LedgeBelow), dir, reach, out var h1, out _)) return false;
            if (!Wall(h1.Normal, up, p) || M.Dot(h1.Normal, dir) > -0.5f) return false;
            var high = basePos + up * (p.LedgeHandHeight + p.LedgeAbove);
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, high, dir, reach + p.LedgeInset, out _, out _)) return false;
            var n = M.NormalizeSafe(M.ProjectOnPlane(h1.Normal, up), -dir);
            var inside = h1.Position - n * p.LedgeInset;
            var start = inside + up * M.Dot(high - inside, up);
            if (!CharacterQueries.RaycastClosest(ref rules, ref world, ref s, start, -up, p.LedgeAbove + p.LedgeBelow + 0.05f, out var h2, out _)) return false;
            if (M.Dot(h2.Normal, up) <= s.Props->MaxGroundedSlopeDotProduct) return false;
            float h = M.Dot(h2.Position - basePos, up);
            if (h < p.LedgeHandHeight - p.LedgeBelow || h > p.LedgeHandHeight + p.LedgeAbove) return false;
            top = h2.Position;
            normal = n;
            body = h2.Body;
            return true;
        }

        static V3 HangPoint(in PlatformerState st, V3 up, in PlatformerParams p) => st.Anchor + st.Normal * (p.LedgeInset + p.Radius + Gap) - up * p.LedgeHandHeight;

        static void Hang<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons pressed, V3 planar, V3 anchorVelocity, in PlatformerParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            if ((pressed & PlatformerButtons.Crouch) != 0)
            {
                st.WallCooldown = p.WallCooldown;
                b.RelativeVelocity = anchorVelocity;
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            if ((pressed & PlatformerButtons.Jump) != 0 || (st.ModeTime >= p.LedgeMinHang && M.Dot(planar, -st.Normal) > 0.5f))
            {
                SetMode(ref st, PlatformerMode.LedgeClimb);
                LedgeClimb(ref b, ref st, up, p, dt, anchorVelocity);
                return;
            }
            var right = M.Cross(up, -st.Normal);
            float side = M.Dot(planar, right);
            if (Abs(side) > 0.2f && dt > 0f && p.ShimmySpeed > 0f) Shimmy(ref rules, ref world, ref s, ref st, side > 0f ? right : -right, Abs(side) * p.ShimmySpeed * dt, p);
            var to = HangPoint(st, up, p) - b.Pose.pos;
            b.RelativeVelocity = dt > 0f ? M.ClampLength(to / dt, 20f) : default;
        }

        static void LedgeClimb(ref CharacterState b, ref PlatformerState st, V3 up, in PlatformerParams p, float dt, V3 anchorVelocity)
        {
            var target = st.Anchor + up * Gap - st.Normal * (p.Radius + 0.1f);
            var d = target - b.Pose.pos;
            float h = M.Dot(d, up);
            if (dt <= 0f) return;
            float au = M.Dot(anchorVelocity, up);
            if (h > 1e-3f + Abs(au) * dt)
            {
                b.RelativeVelocity = up * M.Min(p.LedgeClimbSpeed, h / dt) + (anchorVelocity - up * au);
                return;
            }
            var hd = M.ProjectOnPlane(d, up);
            float l = M.Length(hd);
            if (l < 0.01f + M.Length(anchorVelocity - up * au) * dt || st.ModeTime > 3f)
            {
                b.RelativeVelocity = anchorVelocity;
                SetMode(ref st, PlatformerMode.Ground);
                return;
            }
            b.RelativeVelocity = hd * (M.Min(p.LedgeClimbSpeed, l / dt) / l);
        }

        static bool FindClimb<R, W>(ref R rules, ref W world, ref CharacterStep s, V3 up, V3 planar, in PlatformerParams p, out V3 normal) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            normal = default;
            if (p.ClimbTag == 0 || M.LengthSq(planar) < 0.09f) return false;
            ref var b = ref *s.State;
            var dir = M.Normalize(planar);
            if (!CharacterQueries.RaycastClosest(ref rules, ref world, ref s, b.Pose.pos + up * p.CenterHeight, dir, p.Radius + p.ClimbReach, out var h, out _)) return false;
            if (!HasTag(ref s, h.Material, p.ClimbTag) || Abs(M.Dot(h.Normal, up)) >= 0.5f || M.Dot(h.Normal, dir) > -0.5f) return false;
            normal = M.NormalizeSafe(M.ProjectOnPlane(h.Normal, up), -dir);
            return true;
        }

        static void Climb<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons pressed, V3 move, in PlatformerParams p, in PlatformerEnv env) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            var n = st.Normal;
            var centre = b.Pose.pos + up * p.CenterHeight;
            float climb = M.Clamp(M.Dot(move, -n) + M.Dot(move, up), -1f, 1f);
            if ((pressed & PlatformerButtons.Jump) != 0)
            {
                b.RelativeVelocity = n * p.ClimbJumpOut + up * p.ClimbJumpUp;
                st.WallCooldown = p.WallCooldown;
                st.Coyote = 1e6f;
                st.JumpBuffer = 0f;
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            if ((pressed & PlatformerButtons.Crouch) != 0)
            {
                st.WallCooldown = p.WallCooldown;
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            if (!CharacterQueries.RaycastClosest(ref rules, ref world, ref s, centre, -n, p.Radius + p.ClimbReach + 0.2f, out var h, out float d) || !HasTag(ref s, h.Material, p.ClimbTag))
            {
                if (climb > 0f && CharacterQueries.RaycastClosest(ref rules, ref world, ref s, centre - n * (p.Radius + 0.25f) + up * 0.6f, -up, 2f, out var t, out _)
                    && M.Dot(t.Normal, up) > s.Props->MaxGroundedSlopeDotProduct && M.Dot(t.Position - b.Pose.pos, up) >= 0f)
                {
                    SetAnchor(ref world, ref st, t.Position, st.Normal, t.Body);
                    SetMode(ref st, PlatformerMode.LedgeClimb);
                    LedgeClimb(ref b, ref st, up, p, dt, default);
                    return;
                }
                st.WallCooldown = p.WallCooldown;
                SetMode(ref st, PlatformerMode.Air);
                b.RelativeVelocity = M.ProjectOnPlane(b.RelativeVelocity, n);
                return;
            }
            n = M.NormalizeSafe(M.ProjectOnPlane(h.Normal, up), n);
            st.Normal = n;
            if (climb < 0f && CharacterQueries.RaycastClosest(ref rules, ref world, ref s, b.Pose.pos + up * 0.1f, -up, 0.15f, out var g, out _) && M.Dot(g.Normal, up) > s.Props->MaxGroundedSlopeDotProduct)
            {
                b.RelativeVelocity = default;
                SetMode(ref st, PlatformerMode.Ground);
                return;
            }
            var lat = M.ProjectOnPlane(M.ProjectOnPlane(move, n), up);
            float gap = d - p.Radius - Gap;
            float stick = dt > 0f ? M.Clamp(gap / dt, -3f, 3f) : 0f;
            b.RelativeVelocity = up * (climb * p.ClimbSpeed) + lat * p.ClimbSpeed - n * stick;
        }

        static void Swim(ref CharacterState b, ref PlatformerState st, V3 up, PlatformerButtons held, PlatformerButtons pressed, V3 move, V3 planar, float depth, in PlatformerParams p, float dt)
        {
            var v = b.RelativeVelocity;
            float vu = M.Dot(v, up);
            var vh = v - up * vu;
            if ((pressed & PlatformerButtons.Jump) != 0 && depth < p.SwimJumpDepth)
            {
                b.RelativeVelocity = vh + up * p.SwimJumpSpeed;
                st.Coyote = 1e6f;
                st.JumpBuffer = 0f;
                st.Flags |= PlatformerFlags.Launched;
                st.Flags &= ~PlatformerFlags.InWater;
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            float sub = p.SubmergeDepth > 0f ? M.Clamp(depth / p.SubmergeDepth, 0f, 1f) : 1f;
            vu += M.Dot(st.Gravity, up) * (1f - p.Buoyancy * sub) * dt;
            vu /= 1f + p.SwimDrag * dt;
            float vert = M.Clamp(((held & PlatformerButtons.Jump) != 0 ? 1f : 0f) - ((held & PlatformerButtons.Crouch) != 0 ? 1f : 0f) + M.Dot(move, up), -1f, 1f);
            float k = CharacterMath.GetSharpnessInterpolant(p.SwimSharpness, dt);
            if (vert != 0f) vu += (vert * p.SwimUpSpeed - vu) * k;
            if (depth < p.SwimSurfaceDepth && vu > 0f && dt > 0f) vu = M.Min(vu, M.Max(0f, depth - 0.05f) / dt);
            vh = M.Lerp(vh, planar * p.SwimMaxSpeed, k);
            b.RelativeVelocity = vh + up * vu;
        }

        static void Fly(ref CharacterState b, V3 up, PlatformerButtons held, V3 move, in PlatformerParams p, float dt)
        {
            float vert = ((held & PlatformerButtons.Jump) != 0 ? 1f : 0f) - ((held & PlatformerButtons.Crouch) != 0 ? 1f : 0f);
            var target = M.ClampLength(move + up * vert, 1f) * p.FlyMaxSpeed;
            CharacterControl.InterpolateVelocityTowardsTarget(ref b.RelativeVelocity, target, dt, p.FlySharpness);
        }

        static bool FindAnchor<W>(ref W world, in PlatformerEnv env, V3 centre, V3 up, float range, out V3 anchor, out int body, out V3 local) where W : struct, ICharacterWorld
        {
            anchor = default;
            local = default;
            body = CharacterConstants.None;
            bool found = false;
            float best = range * range;
            for (int k = 0; k < env.AnchorCount; k++)
            {
                var a = env.Anchors[k];
                var d = a - centre;
                if (M.Dot(d, up) <= 0f) continue;
                float d2 = M.LengthSq(d);
                if (d2 > best || (found && d2 == best)) continue;
                best = d2;
                anchor = a;
                found = true;
            }
            for (int k = 0; k < env.BodyAnchorCount; k++)
            {
                ref var ra = ref env.BodyAnchors[k];
                var a = ra.Point;
                if (ra.Body >= 0)
                {
                    if (!world.BodyPose(ra.Body, out var pose)) continue;
                    a = pose.Apply(ra.Point);
                }
                var d = a - centre;
                if (M.Dot(d, up) <= 0f) continue;
                float d2 = M.LengthSq(d);
                if (d2 > best || (found && d2 == best)) continue;
                best = d2;
                anchor = a;
                body = ra.Body;
                local = ra.Point;
                found = true;
            }
            return found;
        }

        static void AnchorTo(ref PlatformerState st, int body, V3 local, V3 localNormal)
        {
            if (body < 0)
            {
                st.AnchorBody = CharacterConstants.None;
                st.Flags &= ~PlatformerFlags.Anchored;
                return;
            }
            st.AnchorBody = body;
            st.LocalAnchor = local;
            st.LocalNormal = localNormal;
            st.Flags |= PlatformerFlags.Anchored;
        }

        internal static void ReleaseAnchor(ref PlatformerState st)
        {
            if (Hangs(st.Mode)) SetMode(ref st, PlatformerMode.Air);
            AnchorTo(ref st, CharacterConstants.None, default, default);
        }

        public static void SetAnchor<W>(ref W world, ref PlatformerState st, V3 point, V3 normal, int body) where W : struct, ICharacterWorld
        {
            st.Anchor = point;
            st.Normal = normal;
            if (body >= 0 && world.CharacterOf(body) < 0 && world.BodyComponents(body, out var pose, out _, out _)) AnchorTo(ref st, body, pose.InverseApply(point), M.Conjugate(pose.rot) * normal);
            else AnchorTo(ref st, CharacterConstants.None, default, default);
        }

        public static bool FollowAnchor<W>(ref W world, ref PlatformerState st, float dt, out V3 velocity) where W : struct, ICharacterWorld
        {
            velocity = default;
            if (!st.Anchored) return true;
            if (!Hangs(st.Mode))
            {
                AnchorTo(ref st, CharacterConstants.None, default, default);
                return true;
            }
            if (!world.BodyPose(st.AnchorBody, out var pose))
            {
                AnchorTo(ref st, CharacterConstants.None, default, default);
                return false;
            }
            var a = pose.Apply(st.LocalAnchor);
            if (dt > 0f) velocity = (a - st.Anchor) / dt;
            st.Anchor = a;
            if (st.Mode != PlatformerMode.Rope) st.Normal = M.NormalizeSafe(M.ProjectOnPlane(pose.rot * st.LocalNormal, st.Up), st.Normal);
            return true;
        }

        static void Shimmy<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, V3 side, float step, in PlatformerParams p) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            var up = st.Up;
            var n = st.Normal;
            var hang = HangPoint(st, up, p);
            if (CharacterQueries.RaycastClosest(ref rules, ref world, ref s, hang + up * p.CenterHeight, side, p.Radius + step + Gap, out _, out _)) return;
            var next = hang + side * step;
            if (!DetectLedge(ref rules, ref world, ref s, next + side * p.ShimmyLead, -n, up, p, out _, out var leadNormal, out _) || M.Dot(leadNormal, n) < p.ShimmyMinNormalDot) return;
            if (!DetectLedge(ref rules, ref world, ref s, next, -n, up, p, out var top, out var normal, out int body) || M.Dot(normal, n) < p.ShimmyMinNormalDot) return;
            SetAnchor(ref world, ref st, top, normal, body);
        }

        static V3 TurnToward(V3 from, V3 to, V3 up, float maxAngle)
        {
            float a = M.Atan2(M.Dot(M.Cross(from, to), up), M.Dot(from, to));
            a = M.Clamp(a, -maxAngle, maxAngle);
            return M.NormalizeSafe(M.ProjectOnPlane(M.AxisAngle(up, a) * from, up), from);
        }

        static void StartGlide(ref CharacterState b, ref PlatformerState st, V3 up)
        {
            var vh = M.ProjectOnPlane(b.RelativeVelocity, up);
            float sp = M.Length(vh);
            st.Normal = sp > 0.5f ? vh * (1f / sp) : M.NormalizeSafe(M.ProjectOnPlane(b.Pose.rot * V3.Forward, up), V3.Forward);
            st.Flags &= ~PlatformerFlags.Jumping;
        }

        static void Glide(ref CharacterState b, ref PlatformerState st, V3 up, V3 planar, in PlatformerParams p, float dt)
        {
            if (M.LengthSq(planar) > 1e-4f) st.Normal = TurnToward(st.Normal, M.Normalize(planar), up, p.GlideTurnRate * dt);
            var v = b.RelativeVelocity;
            float vu = M.Dot(v, up);
            var vh = v - up * vu;
            vh = M.Lerp(vh, st.Normal * p.GlideSpeed, CharacterMath.GetSharpnessInterpolant(p.GlideSharpness, dt));
            if (vu < -p.GlideFallSpeed) vu = -p.GlideFallSpeed + (vu + p.GlideFallSpeed) / (1f + p.GlideBrake * dt);
            else vu = M.Max(vu + M.Dot(st.Gravity, up) * (p.GlideGravityFactor * dt), -p.GlideFallSpeed);
            b.RelativeVelocity = vh + up * vu;
        }

        static void StartRoll(ref CharacterState b, ref PlatformerState st, V3 planar, in PlatformerParams p)
        {
            var up = st.Up;
            var dir = M.LengthSq(planar) > 1e-6f ? M.Normalize(planar) : M.NormalizeSafe(M.ProjectOnPlane(b.Pose.rot * V3.Forward, up), V3.Forward);
            float speed = M.Max(p.RollSpeed, M.Dot(M.ProjectOnPlane(b.RelativeVelocity, up), dir));
            st.Normal = dir;
            st.RollCooldown = p.RollCooldown;
            st.Flags |= PlatformerFlags.Crouched;
            st.Flags &= ~PlatformerFlags.Jumping;
            b.RelativeVelocity = dir * speed;
        }

        static void Roll<R, W>(ref R rules, ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons held, PlatformerButtons pressed, V3 planar, in PlatformerParams p, in PlatformerEnv env) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            st.Flags |= PlatformerFlags.Crouched;
            if (!b.IsGrounded)
            {
                SetMode(ref st, PlatformerMode.Air);
                Locomotion(ref rules, ref world, ref s, ref st, held, pressed, planar, p, env);
                return;
            }
            if (st.JumpBuffer > 0f || (p.JumpBufferTime == 0f && (pressed & PlatformerButtons.Jump) != 0))
            {
                Jump(ref b, ref st, up, p.JumpSpeed);
                return;
            }
            var dir = st.Normal;
            var vh = M.ProjectOnPlane(b.RelativeVelocity, up);
            float hs = M.Length(vh);
            if (hs > 0.1f) dir = vh * (1f / hs);
            if (M.LengthSq(planar) > 1e-4f) dir = TurnToward(dir, M.Normalize(planar), up, p.RollTurnRate * dt);
            st.Normal = dir;
            var tangent = M.NormalizeSafe(CharacterMath.ReorientVectorOnPlaneAlongDirection(dir, b.GroundHit.Normal, up), dir);
            float speed = M.Length(b.RelativeVelocity) + (M.Dot(st.Gravity, tangent) - p.RollFriction) * dt;
            speed = M.Clamp(speed, 0f, p.RollMaxSpeed);
            b.RelativeVelocity = tangent * speed;
            if (speed > 0f && (st.ModeTime < p.RollDuration || speed > p.RollSpeed)) return;
            if ((held & PlatformerButtons.Crouch) == 0 && CanStand(ref rules, ref world, ref s, up, p)) st.Flags &= ~PlatformerFlags.Crouched;
            SetMode(ref st, st.Crouched ? PlatformerMode.Crouch : PlatformerMode.Ground);
        }

        static void Rope<W>(ref W world, ref CharacterStep s, ref PlatformerState st, PlatformerButtons pressed, V3 planar, in PlatformerParams p) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            float dt = s.Dt;
            var up = st.Up;
            if (st.ModeTime > 0f && ((pressed & (PlatformerButtons.Interact | PlatformerButtons.Jump)) != 0))
            {
                if ((pressed & PlatformerButtons.Jump) != 0)
                {
                    b.RelativeVelocity += up * p.RopeJumpSpeed;
                    st.Coyote = 1e6f;
                    st.JumpBuffer = 0f;
                }
                SetMode(ref st, PlatformerMode.Air);
                return;
            }
            var v = b.RelativeVelocity + st.Gravity * dt + planar * (p.RopeAirAcceleration * dt);
            if (dt > 0f)
            {
                var c = b.Pose.pos + up * p.CenterHeight;
                var next = c + v * dt;
                var d = next - st.Anchor;
                float l2 = M.LengthSq(d);
                if (l2 > st.RopeLength * st.RopeLength)
                {
                    float len = M.Length(d);
                    float share = st.Anchored ? RopeReaction(ref world, ref s, st.AnchorBody, st.Anchor, d * (1f / len), (len - st.RopeLength) / dt) : 1f;
                    if (share >= 1f) next = st.Anchor + d * (st.RopeLength / len);
                    else next -= d * ((len - st.RopeLength) / len * share);
                    v = (next - c) / dt;
                }
            }
            b.RelativeVelocity = v;
        }

        public static float RopeReaction<W>(ref W world, ref CharacterStep s, int body, V3 anchor, V3 n, float speed) where W : struct, ICharacterWorld
        {
            ref var props = ref *s.Props;
            if (!props.SimulateDynamicBody || props.Mass <= 0f || !world.IsDynamic(body) || !world.BodyComponents(body, out var xf, out var bv, out var bm)) return 1f;
            float wc = 1f / props.Mass;
            var ang = M.Conjugate(BodyMath.InertiaRotation(xf, bm)) * M.Cross(anchor - BodyMath.WorldCenterOfMass(xf, bm), n);
            float wb = bm.InvMass + M.Dot(ang * ang, bm.InvInertia);
            float w = wc + wb;
            if (w <= 0f) return 1f;
            var nv = bv;
            BodyMath.ApplyImpulse(ref nv, bm, xf, n * (speed / w), anchor);
            s.Context->Deferred.Add(new DeferredImpulse { Body = body, LinearVelocityChange = nv.Linear - bv.Linear, AngularVelocityChange = nv.Angular - bv.Angular });
            return wc / w;
        }

        public static void ApplyShapes(Body* bodies, int* characterBodies, PlatformerState* states, int standShape, int crouchShape, int start, int end)
        {
            if (standShape < 0 || crouchShape < 0) return;
            for (int i = start; i < end; i++)
                bodies[characterBodies[i]].Shape = (states[i].Flags & PlatformerFlags.Crouched) != 0 ? crouchShape : standShape;
        }

        public static void ApplyShapes<B>(ref B bodies, CharacterCollider* colliders, int* characterBodies, PlatformerState* states, int standShape, int crouchShape, int start, int end) where B : struct, IBodyWriter
        {
            if (standShape < 0 || crouchShape < 0) return;
            for (int i = start; i < end; i++)
            {
                int shape = (states[i].Flags & PlatformerFlags.Crouched) != 0 ? crouchShape : standShape;
                colliders[i].Shape = shape;
                bodies.SetShape(characterBodies[i], shape);
            }
        }

        public static ulong Digest(PlatformerState* states, int start, int end)
        {
            ulong h = 14695981039346656037UL;
            for (int i = start; i < end; i++)
            {
                ref var st = ref states[i];
                h = Mix(h, st.Up);
                h = Mix(h, st.Gravity);
                h = Mix(h, st.Anchor);
                h = Mix(h, st.Normal);
                h = Mix(h, st.ModeTime);
                h = Mix(h, st.Coyote);
                h = Mix(h, st.JumpBuffer);
                h = Mix(h, st.HeldJump);
                h = Mix(h, st.DashTime);
                h = Mix(h, st.DashCooldown);
                h = Mix(h, st.WallCooldown);
                h = Mix(h, st.RopeLength);
                h = Mix(h, st.LocalAnchor);
                h = Mix(h, st.LocalNormal);
                h = (h ^ (uint)st.AnchorBody) * 1099511628211UL;
                h = Mix(h, st.RollCooldown);
                h = (h ^ ((uint)st.Mode | (uint)st.Held << 8 | (uint)st.AirJumps << 16 | (uint)st.AirDashes << 24)) * 1099511628211UL;
                h = (h ^ (uint)st.Flags) * 1099511628211UL;
            }
            return h;
        }

        static ulong Mix(ulong h, float f) => (h ^ *(uint*)&f) * 1099511628211UL;

        static ulong Mix(ulong h, V3 v) => Mix(Mix(Mix(h, v.x), v.y), v.z);
    }
}
