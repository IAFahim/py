#if PY_ENTITIES && UNITY_EDITOR
using System.IO;
using UnityEditor;
using UnityEditor.IMGUI.Controls;
using UnityEngine;

namespace Py.Unity
{
    [CustomEditor(typeof(PyBodyAuthoring))]
    public sealed class PyBodyAuthoringEditor : global::UnityEditor.Editor
    {
        readonly BoxBoundsHandle box = new BoxBoundsHandle();
        readonly SphereBoundsHandle sphere = new SphereBoundsHandle();
        readonly CapsuleBoundsHandle capsule = new CapsuleBoundsHandle { heightAxis = CapsuleBoundsHandle.HeightAxis.Y };
        PyBodyAsset? editing;
        bool handles;
        bool previousToolsHidden;
        string report = "";
        MessageType status;

        void OnEnable() => Selection.selectionChanged += Lock;

        void OnDisable()
        {
            Selection.selectionChanged -= Lock;
            Lock();
        }

        void Lock()
        {
            editing = null;
            report = "";
            SetHandles(false);
        }

        void SetHandles(bool enabled)
        {
            if (handles == enabled) return;
            handles = enabled;
            if (enabled) previousToolsHidden = Tools.hidden;
            Tools.hidden = enabled || previousToolsHidden;
            SceneView.RepaintAll();
        }

        public override void OnInspectorGUI()
        {
            DrawDefaultInspector();
            var owner = (PyBodyAuthoring)target;
            var asset = owner.Body;
            if (editing != asset || (editing != null && !AssetDatabase.IsOpenForEdit(editing))) Lock();
            if (asset == null)
            {
                EditorGUILayout.HelpBox("Assign a py Body asset to edit its collision shape.", MessageType.Info);
                return;
            }
            if (!PyBodyGeometry.Supported(asset.Shape))
            {
                Lock();
                EditorGUILayout.HelpBox("Scene handles and fitting support Box, Sphere, Capsule and Cylinder. Choose one of these on the Body asset.", MessageType.Warning);
                return;
            }
            var scale = owner.transform.lossyScale;
            if (!PyBodyGeometry.Editable(scale) || EditorApplication.isPlayingOrWillChangePlaymode)
            {
                Lock();
                EditorGUILayout.HelpBox("Edit outside Play mode with a nonzero scale on every axis.", MessageType.Warning);
                return;
            }
            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Collision shape", EditorStyles.boldLabel);
            using (new EditorGUI.DisabledScope(editing == null))
                Dimensions(asset, scale);
            EditorGUILayout.HelpBox("Dimensions use world metres along the object's local axes. The asset stores unit-scale values. Py uses the absolute scale on each axis.", MessageType.Info);
            if (editing == null)
            {
                EditorGUILayout.HelpBox("Edits affect every object using this asset. Create a copy to edit only this object. Undo restores the assignment and keeps the saved copy in the Project.", MessageType.Info);
                if (GUILayout.Button("Create Editable Copy…")) MakeCopy(owner, asset);
                using (new EditorGUI.DisabledScope(!AssetDatabase.IsOpenForEdit(asset)))
                    if (GUILayout.Button("Edit Shared Asset…") && EditorUtility.DisplayDialog("Edit shared py Body?",
                        "Changes to " + asset.name + " will affect every object using it.", "Edit Shared Asset", "Cancel"))
                        editing = asset;
                return;
            }
            EditorGUILayout.LabelField("Editing", editing.name);
            if (GUILayout.Button("Finish Editing"))
            {
                Lock();
                return;
            }
            using (new EditorGUI.DisabledScope(Selection.activeGameObject != owner.gameObject))
                SetHandles(GUILayout.Toggle(handles, "Edit Shape in Scene", "Button"));
            EditorGUILayout.HelpBox("Fit uses enabled mesh and skinned mesh renderers on this object and its active children. Nested py Bodies fit separately.", MessageType.Info);
            if (GUILayout.Button("Fit to Renderers"))
            {
                status = MessageType.Warning;
                if (PyBodyRenderFit.TryFit(owner, asset.Shape, out var fit, out report))
                {
                    if (Apply(asset, fit, scale, "Fit py Body to Renderers")) status = MessageType.Info;
                    else report = "The fitted dimensions are invalid. Check the mesh bounds and object scale.";
                }
            }
            if (report.Length != 0) EditorGUILayout.HelpBox(report, status);
        }

        void Dimensions(PyBodyAsset asset, Vector3 scale)
        {
            var kind = (PyShapeKind)EditorGUILayout.EnumPopup("Shape", asset.Shape);
            if (kind != asset.Shape && PyBodyGeometry.Supported(kind) && editing == asset)
            {
                Undo.RecordObject(asset, "Change py Body Shape");
                asset.Shape = kind;
                EditorUtility.SetDirty(asset);
                report = "";
                SceneView.RepaintAll();
            }
            var shape = PyBodyGeometry.Scaled(asset, scale);
            EditorGUI.BeginChangeCheck();
            shape.Center = PyAuthoringMath.ToPy(EditorGUILayout.Vector3Field("Centre offset (m)", PyAuthoringMath.ToVector(shape.Center)));
            if (asset.Shape == PyShapeKind.Box)
                shape.BoxSize = PyAuthoringMath.ToPy(EditorGUILayout.Vector3Field("Full size (m)", PyAuthoringMath.ToVector(shape.BoxSize)));
            else
            {
                shape.Radius = EditorGUILayout.DelayedFloatField("Radius (m)", shape.Radius);
                if (asset.Shape != PyShapeKind.Sphere)
                    shape.Height = EditorGUILayout.DelayedFloatField("Full height (m)", shape.Height);
            }
            if (EditorGUI.EndChangeCheck() && editing == asset && Apply(asset, shape, scale, "Edit py Body Dimensions")) report = "";
        }

        void MakeCopy(PyBodyAuthoring owner, PyBodyAsset original)
        {
            var path = EditorUtility.SaveFilePanelInProject("Save py Body Copy", original.name + " Copy", "asset", "Choose a location for this object's Body asset.");
            if (string.IsNullOrEmpty(path)) return;
            path = AssetDatabase.GenerateUniqueAssetPath(path);
            if (string.IsNullOrEmpty(path) || File.Exists(path)) return;
            var copy = Instantiate(original);
            copy.name = Path.GetFileNameWithoutExtension(path);
            AssetDatabase.CreateAsset(copy, path);
            if (!AssetDatabase.Contains(copy))
            {
                DestroyImmediate(copy);
                return;
            }
            Undo.RecordObject(owner, "Assign py Body Copy");
            owner.Body = copy;
            PrefabUtility.RecordPrefabInstancePropertyModifications(owner);
            EditorUtility.SetDirty(owner);
            serializedObject.Update();
            editing = copy;
        }

        bool Apply(PyBodyAsset asset, in PyBodyGeometry scaled, Vector3 scale, string action)
        {
            if (editing != asset || !scaled.TryUnscale(asset.Shape, scale, out var local)) return false;
            var before = PyBodyGeometry.Scaled(asset, scale);
            if (before.Center.Equals(scaled.Center)) local.Center = PyAuthoringMath.ToPy(asset.Center);
            if (before.BoxSize.Equals(scaled.BoxSize)) local.BoxSize = PyAuthoringMath.ToPy(asset.BoxSize);
            if (before.Radius == scaled.Radius) local.Radius = asset.Radius;
            if (before.Height == scaled.Height) local.Height = asset.Height;
            Undo.RecordObject(asset, action);
            local.Apply(asset);
            EditorUtility.SetDirty(asset);
            SceneView.RepaintAll();
            Repaint();
            return true;
        }

        void OnSceneGUI()
        {
            if (!handles) return;
            var owner = (PyBodyAuthoring)target;
            var asset = owner.Body;
            var t = owner.transform;
            var scale = t.lossyScale;
            if (asset == null || asset != editing || !PyBodyGeometry.Editable(scale) || !PyBodyGeometry.Supported(asset.Shape) ||
                EditorApplication.isPlayingOrWillChangePlaymode || Selection.activeGameObject != owner.gameObject)
            {
                Lock();
                return;
            }

            using var scope = new Handles.DrawingScope(new Color(0.25f, 1f, 0.58f), Matrix4x4.TRS(t.position, t.rotation, Vector3.one));
            var geometry = PyBodyGeometry.Scaled(asset, scale);
            EditorGUI.BeginChangeCheck();
            var center = Handles.PositionHandle(PyAuthoringMath.ToVector(geometry.Center), Quaternion.identity);
            switch (asset.Shape)
            {
                case PyShapeKind.Box:
                    box.center = center;
                    box.size = PyAuthoringMath.ToVector(geometry.BoxSize);
                    box.DrawHandle();
                    center = box.center;
                    geometry.BoxSize = PyAuthoringMath.ToPy(box.size);
                    break;
                case PyShapeKind.Sphere:
                    sphere.center = center;
                    sphere.radius = geometry.Radius;
                    sphere.DrawHandle();
                    center = sphere.center;
                    geometry.Radius = sphere.radius;
                    break;
                case PyShapeKind.Capsule:
                    capsule.center = center;
                    capsule.radius = geometry.Radius;
                    capsule.height = geometry.Height;
                    capsule.DrawHandle();
                    center = capsule.center;
                    geometry.Radius = capsule.radius;
                    geometry.Height = capsule.height;
                    break;
                case PyShapeKind.Cylinder:
                    Cylinder(center, ref geometry.Radius, ref geometry.Height);
                    break;
            }
            if (!EditorGUI.EndChangeCheck()) return;
            geometry.Center = PyAuthoringMath.ToPy(center);
            if (Apply(asset, geometry, scale, "Edit py Body Shape")) report = "";
        }

        static void Cylinder(Vector3 center, ref float radius, ref float height)
        {
            float half = height * 0.5f;
            var up = Vector3.up * half;
            Handles.DrawWireDisc(center + up, Vector3.up, radius);
            Handles.DrawWireDisc(center - up, Vector3.up, radius);
            RadiusSide(center, up, Vector3.right, ref radius);
            RadiusSide(center, up, Vector3.left, ref radius);
            RadiusSide(center, up, Vector3.forward, ref radius);
            RadiusSide(center, up, Vector3.back, ref radius);
            Slider(center, Vector3.up, ref half);
            Slider(center, Vector3.down, ref half);
            height = 2f * half;
        }

        static void RadiusSide(Vector3 center, Vector3 up, Vector3 side, ref float radius)
        {
            var edge = center + side * radius;
            Handles.DrawLine(edge + up, edge - up);
            Slider(center, side, ref radius);
        }

        static void Slider(Vector3 center, Vector3 axis, ref float distance)
        {
            var p = center + axis * distance;
            EditorGUI.BeginChangeCheck();
            var moved = Handles.Slider(p, axis, HandleUtility.GetHandleSize(p) * 0.075f, Handles.DotHandleCap, 0f);
            if (EditorGUI.EndChangeCheck()) distance = Mathf.Max(0.0001f, Vector3.Dot(moved - center, axis));
        }
    }
}
#endif
