// The process environment as native code (rcutils, rmw, CycloneDDS) reads it. Swift's RclClient
// uses setenv / getenv / unsetenv; .NET's Environment.SetEnvironmentVariable does not reach the C
// runtime's copy on either platform (Windows: the UCRT keeps its own table, initialised at
// startup; Unix: .NET keeps a private copy), so the native call is made as well.

using System;
using System.Runtime.InteropServices;

namespace CSharpROS2.Native.Rcl
{
    internal static class NativeEnvironment
    {
        private static readonly bool IsWindows = RuntimeInformation.IsOSPlatform(OSPlatform.Windows);

        [DllImport("ucrtbase.dll", EntryPoint = "_wputenv_s", CharSet = CharSet.Unicode,
            CallingConvention = CallingConvention.Cdecl)]
        private static extern int WinPutEnv(string name, string value);

        [DllImport("libc", EntryPoint = "setenv", CallingConvention = CallingConvention.Cdecl)]
        private static extern int UnixSetEnv([MarshalAs(UnmanagedType.LPUTF8Str)] string name,
            [MarshalAs(UnmanagedType.LPUTF8Str)] string value, int overwrite);

        [DllImport("libc", EntryPoint = "unsetenv", CallingConvention = CallingConvention.Cdecl)]
        private static extern int UnixUnsetEnv([MarshalAs(UnmanagedType.LPUTF8Str)] string name);

        [DllImport("libc", EntryPoint = "getenv", CallingConvention = CallingConvention.Cdecl)]
        private static extern IntPtr UnixGetEnv([MarshalAs(UnmanagedType.LPUTF8Str)] string name);

        /// <summary>The value native code sees, or null when unset.</summary>
        internal static string? Get(string name)
        {
            if (!IsWindows)
            {
                try
                {
                    var p = UnixGetEnv(name);
                    return p == IntPtr.Zero ? null : PtrToUtf8(p);
                }
                catch (Exception e) when (e is DllNotFoundException || e is EntryPointNotFoundException)
                {
                }
            }
            // Windows: _wputenv_s also updates the OS environment block, so the two agree.
            var value = Environment.GetEnvironmentVariable(name);
            return string.IsNullOrEmpty(value) ? null : value;
        }

        /// <summary>Set (or, for null, unset) <paramref name="name"/> for managed and native readers.</summary>
        internal static void Set(string name, string? value)
        {
            Environment.SetEnvironmentVariable(name, value);
            try
            {
                if (IsWindows)
                {
                    // An empty value removes the variable (the CRT's _putenv semantics).
                    WinPutEnv(name, value ?? "");
                }
                else if (value == null)
                {
                    UnixUnsetEnv(name);
                }
                else
                {
                    UnixSetEnv(name, value, 1);
                }
            }
            catch (Exception e) when (e is DllNotFoundException || e is EntryPointNotFoundException)
            {
                // No C runtime to update (should not happen on supported platforms).
            }
        }

        private static unsafe string PtrToUtf8(IntPtr p)
        {
            var b = (byte*)p;
            int n = 0;
            while (b[n] != 0) n++;
            return System.Text.Encoding.UTF8.GetString(b, n);
        }
    }
}
