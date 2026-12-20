using System.Security.Cryptography;
using System.Text;

namespace Py.Unity.Tests;

static class Repo
{
    public static readonly string Root = Find();
    public static string Package => Path.Combine(Root, "unity", "com.iafahim.py");

    static string Find()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d != null && !File.Exists(Path.Combine(d.FullName, "py.slnx"))) d = d.Parent;
        return d?.FullName ?? throw new DirectoryNotFoundException("py.slnx");
    }

    public static string Rel(string root, string path) => Path.GetRelativePath(root, path).Replace('\\', '/');

    public static string Guid(string rel) => rel == "studio-demos.json"
        ? "83d67e98b39ae01ebbce582fb50daf8b"
        : Convert.ToHexStringLower(MD5.HashData(Encoding.UTF8.GetBytes("com.iafahim.py/" + rel)));

    public static IEnumerable<string> Sources(string dir) => Directory
        .EnumerateFiles(dir, "*.cs", SearchOption.AllDirectories)
        .Where(f => !Rel(dir, f).StartsWith("bin/") && !Rel(dir, f).StartsWith("obj/"))
        .Select(f => Rel(dir, f))
        .OrderBy(f => f, StringComparer.Ordinal);
}
