#if PY_ENTITIES && UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.Serialization.Json;
using System.Text;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace Py.Unity
{
    public static class PySceneExport
    {
        public static bool CanExport
        {
            get
            {
                var scene = SceneManager.GetActiveScene();
                return !EditorApplication.isPlayingOrWillChangePlaymode && scene.isLoaded &&
                    scene.GetRootGameObjects().Any(root => root.GetComponentInChildren<PyWorldAuthoring>(true) != null);
            }
        }

        [MenuItem("Tools/py/Export scene JSON")]
        static void Export()
        {
            try
            {
                string path = EditorUtility.SaveFilePanel("Export py scene", "", "physics", "json");
                if (string.IsNullOrEmpty(path)) return;
                if (!string.Equals(Path.GetExtension(path), ".json", StringComparison.OrdinalIgnoreCase))
                    throw new ArgumentException("Choose a .json file.");
                WriteFile(path);
            }
            catch (Exception error)
            {
                EditorUtility.DisplayDialog("py export failed", error.Message, "OK");
            }
        }

        public static void Write(string directory)
        {
            if (!Directory.Exists(directory) || Directory.EnumerateFileSystemEntries(directory).Any())
                throw new ArgumentException("Choose an existing empty directory for py.");
            WriteFile(Path.Combine(directory, "physics.json"));
        }

        static void WriteFile(string path)
        {
            if (!CanExport) throw new InvalidOperationException("Open a scene containing a py World in Edit Mode.");
            var scene = Capture(SceneManager.GetActiveScene());
            string temporary = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
            try
            {
                using (var stream = new FileStream(temporary, FileMode.CreateNew, FileAccess.Write))
                using (var writer = JsonReaderWriterFactory.CreateJsonWriter(stream, new UTF8Encoding(false, true), false, true))
                    new DataContractJsonSerializer(typeof(PyRigidScene)).WriteObject(writer, scene);
                if (File.Exists(path)) File.Replace(temporary, path, null);
                else File.Move(temporary, path);
            }
            finally
            {
                if (File.Exists(temporary)) File.Delete(temporary);
            }
        }

        static PyRigidScene Capture(Scene scene)
        {
            var document = new PyRigidScene();
            var names = new HashSet<(Type, string)>();
            bool hasWorld = false;
            foreach (var root in scene.GetRootGameObjects().OrderBy(root => root.transform.GetSiblingIndex()))
            foreach (var source in root.GetComponentsInChildren<MonoBehaviour>(true))
            {
                if (source == null) throw new InvalidOperationException($"Resolve missing scripts under {root.name}.");
                if (!(source is PyWorldAuthoring || source is PyBodyAuthoring || source is PyJointAuthoring ||
                      source is PyCharacterAuthoring || source is PyVehicleAuthoring ||
                      source is PyPlatformerZoneAuthoring || source is PyRopeAnchorAuthoring)) continue;
                string id = source.name;
                if (!source.isActiveAndEnabled)
                    throw new InvalidOperationException($"Enable {id} and its parents or move it outside the exported scene.");
                if (string.IsNullOrWhiteSpace(id) || !names.Add((source.GetType(), id)))
                    throw new InvalidOperationException($"Give each {source.GetType().Name} a unique nonempty name. Check '{id}'.");
                ValidateFields(source, id);
                if (source is PyBodyAuthoring || source is PyCharacterAuthoring || source is PyVehicleAuthoring)
                {
                    var physicsRoots = source.GetComponents<MonoBehaviour>().Count(c =>
                        c is PyBodyAuthoring || c is PyCharacterAuthoring || c is PyVehicleAuthoring);
                    if (physicsRoots > 1) throw new InvalidOperationException($"Keep one body, character or vehicle on '{id}'.");
                }
                var t = source.transform;
                var pose = PyAuthoringMath.ToPose(t.position, t.rotation);
                switch (source)
                {
                    case PyWorldAuthoring world:
                        if (hasWorld) throw new InvalidOperationException("Keep only one py World in the active scene.");
                        document.World = Require(world.Settings, id, "World Settings").ToSettings();
                        hasWorld = true;
                        break;
                    case PyBodyAuthoring body:
                        var asset = Require(body.Body, id, "Body");
                        var definition = asset.ToDefinition(t.position, t.rotation, t.lossyScale);
                        var size = definition.Size;
                        if (size.x <= 0 || (definition.Shape == PyShapeKind.Box && (size.y <= 0 || size.z <= 0)) ||
                            (definition.Shape == PyShapeKind.Cylinder && size.y <= 0))
                            throw new InvalidOperationException($"{id} needs a positive shape size and scale.");
                        document.Bodies.Add(new PyRigidScene.RigidBody { Id = id, Definition = definition });
                        break;
                    case PyJointAuthoring joint:
                        document.Joints.Add(Constraint(joint, scene));
                        break;
                    case PyCharacterAuthoring actor:
                        var character = Require(actor.Character, id, "Character");
                        var bodySettings = character.ToDefinition();
                        var control = character.ToControl();
                        var player = new PyRigidScene.Character
                        {
                            Id = id, Pose = pose, Definition = bodySettings, Control = control
                        };
                        if (actor.Platformer != null)
                        {
                            ValidateFields(actor.Platformer, id);
                            player.Platformer = actor.Platformer.ToDefinition(bodySettings, control);
                        }
                        document.Characters.Add(player);
                        break;
                    case PyVehicleAuthoring car:
                        document.Vehicles.Add(Vehicle(car, pose));
                        break;
                    case PyPlatformerZoneAuthoring zone:
                        document.Zones.Add(new PyRigidScene.Zone { Id = id, Definition = zone.ToZone(t.position, t.lossyScale) });
                        break;
                    case PyRopeAnchorAuthoring anchor:
                        var point = PyAuthoringMath.ToPy(t.position);
                        string target = "";
                        if (anchor.Body != null)
                        {
                            var link = Body(anchor.Body, scene, id);
                            target = link.name;
                            var parent = link.transform;
                            point = PyAuthoringMath.ToPose(parent.position, parent.rotation).InverseApply(point);
                        }
                        document.Anchors.Add(new PyRigidScene.Anchor { Id = id, Body = target, Point = point });
                        break;
                }
            }
            if (!hasWorld) throw new InvalidOperationException("Add a py World with World Settings to the active scene.");
            Validate(document, scene.name);
            return document;
        }

        static T Require<T>(T? value, string id, string field) where T : Object
        {
            if (value == null) throw new InvalidOperationException($"Assign {field} on '{id}'.");
            ValidateFields(value, id);
            return value;
        }

        static void ValidateFields(Object source, string id)
        {
            foreach (var field in source.GetType().GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.DeclaredOnly))
            {
                var value = field.GetValue(source);
                if (typeof(Object).IsAssignableFrom(field.FieldType))
                {
                    if (value is Object reference && reference == null)
                        throw new InvalidOperationException($"Repair or clear the missing {field.Name} on '{id}'.");
                    continue;
                }
                Validate(value, id + "." + field.Name);
                if (!(value is float || value is int)) continue;
                float number = Convert.ToSingle(value);
                var minimum = field.GetCustomAttribute<MinAttribute>();
                var range = field.GetCustomAttribute<RangeAttribute>();
                if (minimum != null && number < minimum.min)
                    throw new InvalidOperationException($"{id}.{field.Name} must be at least {minimum.min}.");
                if (range != null && (number < range.min || number > range.max))
                    throw new InvalidOperationException($"{id}.{field.Name} must be between {range.min} and {range.max}.");
            }
        }

        static PyBodyAuthoring Body(PyBodyAuthoring? body, Scene scene, string id)
        {
            if (body == null || body.gameObject.scene != scene || !body.isActiveAndEnabled || body.Body == null)
                throw new InvalidOperationException($"Assign '{id}' a configured active py Body in this scene.");
            return body;
        }

        static PyRigidScene.Constraint Constraint(PyJointAuthoring source, Scene scene)
        {
            var a = Body(source.BodyA, scene, source.name);
            var b = Body(source.BodyB, scene, source.name);
            if (a == b) throw new InvalidOperationException($"{source.name} needs two distinct bodies.");
            var joint = source.ToDefinition(default, default, a.transform.lossyScale, b.transform.lossyScale).Constraint;
            return new PyRigidScene.Constraint
            {
                Id = source.name, BodyA = a.name, BodyB = b.name, Order = source.Order, Type = joint.Type,
                FrameA = joint.FrameA, FrameB = joint.FrameB, MinDistance = joint.MinDistance,
                MaxDistance = joint.MaxDistance, LowerAngle = joint.LowerAngle, UpperAngle = joint.UpperAngle,
                BreakImpulse = joint.BreakImpulse, EnableLimit = joint.EnableLimit != 0,
                EnableMotor = joint.EnableMotor != 0, MotorSpeed = joint.MotorSpeed, MaxMotorTorque = joint.MaxMotorTorque,
                EnableDrive = joint.EnableDrive != 0, TargetPosition = joint.Drive.TargetPosition,
                Stiffness = joint.Drive.Stiffness, Damping = joint.Drive.Damping, MaxForce = joint.Drive.MaxForce
            };
        }

        static PyRigidScene.Vehicle Vehicle(PyVehicleAuthoring source, Pose pose)
        {
            var asset = Require(source.Vehicle, source.name, "Vehicle");
            if (asset.Wheels == null || asset.Wheels.Length == 0 || asset.Wheels.Length > Vehicles.VehicleSimulation.MaxWheelsPerVehicle ||
                asset.TorqueCurve == null || asset.TorqueCurve.Length == 0 || asset.ForwardGears == null || asset.ForwardGears.Length == 0)
                throw new InvalidOperationException($"{source.name} needs 1 to {Vehicles.VehicleSimulation.MaxWheelsPerVehicle} wheels, torque points and forward gears.");
            var definition = asset.ToDefinition();
            var half = definition.HalfExtents;
            if (half.x <= 0 || half.y <= 0 || half.z <= 0 || definition.Mass <= 0)
                throw new InvalidOperationException($"{source.name} needs positive chassis dimensions and mass.");
            var vehicle = new PyRigidScene.Vehicle
            {
                Id = source.name, Pose = pose, Definition = definition,
                Wheels = new Vehicles.WheelSpec[asset.Wheels.Length], Table = new float[asset.TableLength]
            };
            for (int i = 0; i < vehicle.Wheels.Length; i++)
            {
                var wheel = asset.ToWheel(i);
                if (wheel.AxlePair < -1 || wheel.AxlePair >= vehicle.Wheels.Length || wheel.AxlePair == i)
                    throw new InvalidOperationException($"{source.name} wheel {i} needs a different axle partner or -1.");
                vehicle.Wheels[i] = wheel;
            }
            for (int i = 0; i < vehicle.Table.Length; i++) vehicle.Table[i] = asset.TableValue(i);
            return vehicle;
        }

        static void Validate(object? value, string path)
        {
            if (value == null || value is string) return;
            if (value is float number && (float.IsInfinity(number) || float.IsNaN(number)))
                throw new InvalidOperationException($"Enter a finite number for {path}.");
            var type = value.GetType();
            if (type.IsEnum && !type.IsDefined(typeof(FlagsAttribute), false) && !Enum.IsDefined(type, value))
                throw new InvalidOperationException($"Select a supported value for {path}.");
            if (type.IsPrimitive || type.IsEnum) return;
            if (value is System.Collections.IEnumerable entries)
            {
                int index = 0;
                foreach (var entry in entries) Validate(entry, $"{path}[{index++}]");
                return;
            }
            foreach (var field in type.GetFields(BindingFlags.Instance | BindingFlags.Public))
                Validate(field.GetValue(value), path + "." + field.Name);
        }
    }
}
#endif
