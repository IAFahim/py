#if PY_ENTITIES && UNITY_EDITOR
using System;
using System.Collections.Generic;
using Unity.Collections;
using UnityEditor;
using UnityEngine;

namespace Py.Unity
{
    internal static class PyBodyRenderFit
    {
        internal static bool TryFit(PyBodyAuthoring owner, PyShapeKind kind, out PyBodyGeometry geometry, out string report)
        {
            var t = owner.transform;
            var worldToBody = Matrix4x4.TRS(t.position, t.rotation, Vector3.one).inverse;
            var points = new List<V3>();
            int meshes = 0, bounds = 0;
            foreach (var renderer in owner.GetComponentsInChildren<Renderer>())
            {
                if (!renderer.enabled || !renderer.gameObject.activeInHierarchy) continue;
                if (renderer.GetComponentInParent<PyBodyAuthoring>() != owner) continue;
                var toBody = worldToBody * renderer.transform.localToWorldMatrix;
                if (renderer is SkinnedMeshRenderer skinned)
                {
                    if (skinned.sharedMesh == null) continue;
                    var baked = new Mesh();
                    try
                    {
                        skinned.BakeMesh(baked, false);
                        if (AppendMesh(baked, toBody, points)) meshes++;
                        else if (AppendBounds(renderer.localBounds, toBody, points)) bounds++;
                    }
                    finally
                    {
                        UnityEngine.Object.DestroyImmediate(baked);
                    }
                }
                else if (renderer is MeshRenderer && renderer.TryGetComponent<MeshFilter>(out var filter) && filter.sharedMesh != null)
                {
                    if (AppendMesh(filter.sharedMesh, toBody, points)) meshes++;
                    else if (AppendBounds(renderer.localBounds, toBody, points)) bounds++;
                }
            }
            if (!PyBodyGeometry.TryFit(kind, points, out geometry))
            {
                report = "No usable geometry found. Enable a Mesh Renderer or Skinned Mesh Renderer with a mesh on this object or an active child.";
                return false;
            }
            report = $"Fitted {meshes} meshes and {bounds} renderer bounds.";
            return true;
        }

        static bool AppendMesh(Mesh mesh, Matrix4x4 toBody, List<V3> points)
        {
            if (mesh.vertexCount == 0) return false;
            try
            {
                using var data = MeshUtility.AcquireReadOnlyMeshData(mesh);
                using var vertices = new NativeArray<Vector3>(data[0].vertexCount, Allocator.TempJob, NativeArrayOptions.UninitializedMemory);
                data[0].GetVertices(vertices);
                for (int i = 0; i < vertices.Length; i++)
                    points.Add(PyAuthoringMath.ToPy(toBody.MultiplyPoint3x4(vertices[i])));
                return true;
            }
            catch (Exception error) when (error is InvalidOperationException || error is ArgumentException || error is UnityException)
            {
                return false;
            }
        }

        static bool AppendBounds(Bounds box, Matrix4x4 toBody, List<V3> points)
        {
            if (box.size == Vector3.zero) return false;
            var min = box.min;
            var max = box.max;
            for (int i = 0; i < 8; i++)
            {
                var point = new Vector3((i & 1) != 0 ? max.x : min.x, (i & 2) != 0 ? max.y : min.y, (i & 4) != 0 ? max.z : min.z);
                points.Add(PyAuthoringMath.ToPy(toBody.MultiplyPoint3x4(point)));
            }
            return true;
        }
    }
}
#endif
