using System;

namespace UnityEngine
{
    public static class Debug
    {
        public static string? LastError;

        public static void LogError(object message) => LastError = message.ToString();
    }
}

namespace UnityEditor
{
    [AttributeUsage(AttributeTargets.Method)]
    public sealed class InitializeOnLoadMethodAttribute : Attribute
    {
    }
}
