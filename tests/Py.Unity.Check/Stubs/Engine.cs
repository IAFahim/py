#nullable disable
using System;
using System.Collections.Generic;

namespace UnityEngine.Pool
{
    public static class DictionaryPool<TKey, TValue>
    {
        public static IDisposable Get(out Dictionary<TKey, TValue> value)
        {
            value = new Dictionary<TKey, TValue>();
            return null;
        }
    }

    public static class ListPool<T>
    {
        public static IDisposable Get(out List<T> value)
        {
            value = new List<T>();
            return null;
        }
    }
}

namespace UnityEngine
{
    public static class Debug
    {
        public static string LastError;

        public static void LogError(object message) => LastError = message.ToString();

        public static void LogError(object message, Object context) => LastError = message.ToString();

        public static void Log(object message)
        {
        }

        public static void LogWarning(object message)
        {
        }
    }

    public class Object
    {
        public string name { get; set; }

        public static void DestroyImmediate(Object obj)
        {
        }
    }

    public class Component : Object
    {
        public Transform transform => null;
        public void GetComponentsInChildren<T>(bool includeInactive, List<T> results) where T : Component
        {
        }
    }

    public class Behaviour : Component
    {
    }

    public class MonoBehaviour : Behaviour
    {
    }

    public class ScriptableObject : Object
    {
        public static T CreateInstance<T>() where T : ScriptableObject => (T)Activator.CreateInstance(typeof(T));
    }

    public class Transform : Component
    {
        public Transform root => this;
        public int GetSiblingIndex() => 0;
        public Vector3 position { get; set; }
        public Quaternion rotation { get; set; }
        public Vector3 lossyScale => Vector3.one;
        public Vector3 localPosition { get; set; }
        public Quaternion localRotation { get; set; }
        public Vector3 localScale { get; set; }

        public void LookAt(Vector3 worldPosition)
        {
        }

        public void SetParent(Transform parent, bool worldPositionStays)
        {
        }
    }

    public struct Vector3
    {
        public float x;
        public float y;
        public float z;

        public Vector3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static Vector3 zero => default;
        public static Vector3 one => new Vector3(1f, 1f, 1f);
        public static Vector3 operator +(Vector3 a, Vector3 b) => new Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vector3 operator -(Vector3 a, Vector3 b) => new Vector3(a.x - b.x, a.y - b.y, a.z - b.z);
        public static Vector3 operator *(Vector3 a, float d) => new Vector3(a.x * d, a.y * d, a.z * d);
    }

    public struct Quaternion
    {
        public float x;
        public float y;
        public float z;
        public float w;

        public Quaternion(float x, float y, float z, float w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public static Quaternion identity => new Quaternion(0f, 0f, 0f, 1f);

        public static Quaternion Euler(float x, float y, float z) => identity;
    }

    public struct Matrix4x4
    {
        public static Matrix4x4 TRS(Vector3 pos, Quaternion q, Vector3 s) => default;
    }

    public struct LayerMask
    {
        public int value { get; set; }

        public static implicit operator LayerMask(int intVal) => new LayerMask { value = intVal };
        public static implicit operator int(LayerMask mask) => mask.value;
    }

    public static class Gizmos
    {
        public static Matrix4x4 matrix { get; set; }
        public static void DrawWireSphere(Vector3 center, float radius)
        {
        }
        public static void DrawWireCube(Vector3 center, Vector3 size)
        {
        }
        public static void DrawLine(Vector3 from, Vector3 to)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class HeaderAttribute : Attribute
    {
        public HeaderAttribute(string header)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class TooltipAttribute : Attribute
    {
        public TooltipAttribute(string tooltip)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class MinAttribute : Attribute
    {
        public MinAttribute(float min)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Field)]
    public sealed class RangeAttribute : Attribute
    {
        public RangeAttribute(float min, float max)
        {
        }
    }

    [AttributeUsage(AttributeTargets.Class)]
    public sealed class CreateAssetMenuAttribute : Attribute
    {
        public string menuName { get; set; }
        public string fileName { get; set; }
    }

    [AttributeUsage(AttributeTargets.Class)]
    public sealed class DisallowMultipleComponent : Attribute
    {
    }

    [AttributeUsage(AttributeTargets.Class)]
    public sealed class AddComponentMenu : Attribute
    {
        public AddComponentMenu(string menuName)
        {
        }
    }
}

namespace UnityEditor
{
    [AttributeUsage(AttributeTargets.Method)]
    public sealed class InitializeOnLoadMethodAttribute : Attribute
    {
    }
}
