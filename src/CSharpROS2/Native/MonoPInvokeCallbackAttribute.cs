// Marks static methods that native code calls back. IL2CPP (Unity) matches the attribute by
// its full name `AOT.MonoPInvokeCallbackAttribute`, so it is defined here rather than taken
// from UnityEngine; on .NET it has no effect.

using System;

namespace AOT
{
    [AttributeUsage(AttributeTargets.Method)]
    internal sealed class MonoPInvokeCallbackAttribute : Attribute
    {
        public Type DelegateType { get; }

        public MonoPInvokeCallbackAttribute(Type delegateType) => DelegateType = delegateType;
    }
}
