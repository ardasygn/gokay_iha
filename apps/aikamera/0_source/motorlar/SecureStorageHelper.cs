using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace aikamera.motorlar
{
    /// <summary>
    /// Windows DPAPI (crypt32.dll CryptProtectData / CryptUnprotectData) tabanlı güvenli yerel depolama yardımcısı.
    /// Verileri %LocalAppData%\GOKAY\aikamera\ altında kullanıcı kapsamlı şifreli blob olarak saklar.
    /// </summary>
    public static class SecureStorageHelper
    {
        private const int CRYPTPROTECT_UI_FORBIDDEN = 0x1;

        [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
        private struct DATA_BLOB
        {
            public int cbData;
            public IntPtr pbData;
        }

        [DllImport("crypt32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool CryptProtectData(
            ref DATA_BLOB pDataIn,
            string? szDataDescr,
            IntPtr pOptionalEntropy,
            IntPtr pvReserved,
            IntPtr pPromptStruct,
            int dwFlags,
            out DATA_BLOB pDataOut);

        [DllImport("crypt32.dll", SetLastError = true, CharSet = CharSet.Unicode)]
        private static extern bool CryptUnprotectData(
            ref DATA_BLOB pDataIn,
            IntPtr ppszDataDescr,
            IntPtr pOptionalEntropy,
            IntPtr pvReserved,
            IntPtr pPromptStruct,
            int dwFlags,
            out DATA_BLOB pDataOut);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern IntPtr LocalFree(IntPtr hMem);

        public static string StorageDirectory =>
            Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "GOKAY",
                "aikamera");

        public static string GetStoragePath(string fileName)
        {
            Directory.CreateDirectory(StorageDirectory);
            return Path.Combine(StorageDirectory, fileName);
        }

        public static byte[] Protect(byte[] plaintext)
        {
            if (plaintext == null) throw new ArgumentNullException(nameof(plaintext));
            if (plaintext.Length == 0) return Array.Empty<byte>();

            var inBlob = new DATA_BLOB();
            var outBlob = new DATA_BLOB();
            IntPtr inPtr = IntPtr.Zero;

            try
            {
                inPtr = Marshal.AllocHGlobal(plaintext.Length);
                Marshal.Copy(plaintext, 0, inPtr, plaintext.Length);
                inBlob.cbData = plaintext.Length;
                inBlob.pbData = inPtr;

                if (!CryptProtectData(
                    ref inBlob,
                    "GOKAY_AIKAMERA_DPAPI",
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    CRYPTPROTECT_UI_FORBIDDEN,
                    out outBlob))
                {
                    int err = Marshal.GetLastWin32Error();
                    throw new CryptographicException($"DPAPI CryptProtectData başarısız (Win32={err}).");
                }

                byte[] encrypted = new byte[outBlob.cbData];
                if (outBlob.cbData > 0)
                {
                    Marshal.Copy(outBlob.pbData, encrypted, 0, outBlob.cbData);
                }
                return encrypted;
            }
            finally
            {
                if (inPtr != IntPtr.Zero)
                {
                    Marshal.FreeHGlobal(inPtr);
                }
                if (outBlob.pbData != IntPtr.Zero)
                {
                    LocalFree(outBlob.pbData);
                }
            }
        }

        public static byte[] Unprotect(byte[] ciphertext)
        {
            if (ciphertext == null) throw new ArgumentNullException(nameof(ciphertext));
            if (ciphertext.Length == 0) return Array.Empty<byte>();

            var inBlob = new DATA_BLOB();
            var outBlob = new DATA_BLOB();
            IntPtr inPtr = IntPtr.Zero;

            try
            {
                inPtr = Marshal.AllocHGlobal(ciphertext.Length);
                Marshal.Copy(ciphertext, 0, inPtr, ciphertext.Length);
                inBlob.cbData = ciphertext.Length;
                inBlob.pbData = inPtr;

                if (!CryptUnprotectData(
                    ref inBlob,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    IntPtr.Zero,
                    CRYPTPROTECT_UI_FORBIDDEN,
                    out outBlob))
                {
                    int err = Marshal.GetLastWin32Error();
                    throw new CryptographicException($"DPAPI CryptUnprotectData başarısız (Win32={err}).");
                }

                byte[] decrypted = new byte[outBlob.cbData];
                if (outBlob.cbData > 0)
                {
                    Marshal.Copy(outBlob.pbData, decrypted, 0, outBlob.cbData);
                }
                return decrypted;
            }
            finally
            {
                if (inPtr != IntPtr.Zero)
                {
                    Marshal.FreeHGlobal(inPtr);
                }
                if (outBlob.pbData != IntPtr.Zero)
                {
                    LocalFree(outBlob.pbData);
                }
            }
        }

        public static void SaveString(string fileName, string plaintext)
        {
            byte[] plainBytes = Encoding.UTF8.GetBytes(plaintext ?? string.Empty);
            try
            {
                byte[] protectedBytes = Protect(plainBytes);
                string path = GetStoragePath(fileName);
                File.WriteAllBytes(path, protectedBytes);
            }
            finally
            {
                CryptographicOperations.ZeroMemory(plainBytes);
            }
        }

        public static string? LoadString(string fileName)
        {
            string path = GetStoragePath(fileName);
            if (!File.Exists(path)) return null;

            byte[] protectedBytes = File.ReadAllBytes(path);
            if (protectedBytes.Length == 0) return null;

            byte[] plainBytes = Unprotect(protectedBytes);
            try
            {
                return Encoding.UTF8.GetString(plainBytes);
            }
            finally
            {
                CryptographicOperations.ZeroMemory(plainBytes);
            }
        }

        public static void SaveJson<T>(string fileName, T data)
        {
            string json = JsonSerializer.Serialize(data);
            SaveString(fileName, json);
        }

        public static T? LoadJson<T>(string fileName)
        {
            string? json = LoadString(fileName);
            if (string.IsNullOrWhiteSpace(json)) return default;
            return JsonSerializer.Deserialize<T>(json);
        }

        public static bool Exists(string fileName)
        {
            string path = Path.Combine(StorageDirectory, fileName);
            return File.Exists(path);
        }

        public static void Delete(string fileName)
        {
            string path = Path.Combine(StorageDirectory, fileName);
            if (File.Exists(path))
            {
                File.Delete(path);
            }
        }
    }
}
