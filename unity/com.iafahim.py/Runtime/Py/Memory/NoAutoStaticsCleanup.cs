using System;

namespace Unity.Scripting.LifecycleManagement
{
    [AttributeUsage(AttributeTargets.Class | AttributeTargets.Struct | AttributeTargets.Field, Inherited = false)]
    sealed class NoAutoStaticsCleanupAttribute : Attribute
    {
    }
}
