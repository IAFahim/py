using System.Text.RegularExpressions;
using Xunit;

namespace Py.Unity.Tests;

public class SyncTests
{
    [Theory]
    [InlineData("Py")]
    [InlineData("Py.Character")]
    [InlineData("Py.Vehicles")]
    public void UnityCopyEqualsSource(string assembly)
    {
        string src = Path.Combine(Repo.Root, "src", assembly);
        string dst = Path.Combine(Repo.Package, "Runtime", assembly);
        var expected = Repo.Sources(src).Where(f => !f.StartsWith("Host/")).ToArray();
        var actual = Repo.Sources(dst).Where(f => !f.StartsWith("Host/")).ToArray();
        Assert.Equal(expected, actual);
        foreach (var f in expected)
            Assert.True(File.ReadAllBytes(Path.Combine(src, f)).AsSpan().SequenceEqual(File.ReadAllBytes(Path.Combine(dst, f))), $"{assembly}/{f} differs from src; run tools/sync-unity.sh");
        Assert.True(File.Exists(Path.Combine(dst, assembly + ".asmdef")));
        Assert.Equal("-nullable:enable\n", File.ReadAllText(Path.Combine(dst, "csc.rsp")));
    }

    [Fact]
    public void EveryAssetHasAStableMeta()
    {
        string pkg = Repo.Package;
        var entries = Directory.EnumerateFileSystemEntries(pkg, "*", SearchOption.AllDirectories).Where(p => !p.EndsWith(".meta") && !p.EndsWith(".gen.csproj") && !p.EndsWith(".gen.props") && Repo.Rel(pkg, p) != "Samples~").ToArray();
        var guids = new HashSet<string>();
        foreach (var e in entries)
        {
            string rel = Repo.Rel(pkg, e);
            string meta = e + ".meta";
            Assert.True(File.Exists(meta), $"{rel} has no .meta; run tools/sync-unity.sh");
            var m = Regex.Match(File.ReadAllText(meta), "^guid: ([0-9a-f]{32})\\r?$", RegexOptions.Multiline);
            Assert.True(m.Success, rel);
            Assert.True(Repo.Guid(rel) == m.Groups[1].Value, $"{rel} has an unexpected GUID");
            Assert.True(guids.Add(m.Groups[1].Value), rel);
        }
        foreach (var meta in Directory.EnumerateFiles(pkg, "*.meta", SearchOption.AllDirectories))
        {
            Assert.False(meta.EndsWith(".gen.props.meta") || meta.EndsWith(".gen.csproj.meta"), $"project file metadata {Repo.Rel(pkg, meta)}");
            Assert.True(File.Exists(meta[..^5]) || Directory.Exists(meta[..^5]), $"orphan {Repo.Rel(pkg, meta)}");
        }
    }

    [Fact]
    public void PackageVersionMatchesPyVersion()
    {
        string props = File.ReadAllText(Path.Combine(Repo.Root, "Directory.Build.props"));
        string version = Regex.Match(props, "<PyVersion>(.*)</PyVersion>").Groups[1].Value;
        string json = File.ReadAllText(Path.Combine(Repo.Package, "package.json"));
        Assert.Contains("\"name\": \"com.iafahim.py\"", json);
        Assert.Contains($"\"version\": \"{version}\"", json);
    }

    [Fact]
    public void OnlyTheHostFolderTouchesUnity()
    {
        foreach (var a in new[] { "Py", "Py.Character", "Py.Vehicles" })
        {
            string dir = Path.Combine(Repo.Package, "Runtime", a);
            string asmdef = File.ReadAllText(Path.Combine(dir, a + ".asmdef"));
            Assert.Contains(a == "Py" ? "\"noEngineReferences\": false" : "\"noEngineReferences\": true", asmdef);
            Assert.Contains("\"allowUnsafeCode\": true", asmdef);
            foreach (var f in Repo.Sources(dir).Where(f => !f.StartsWith("Host/")))
                Assert.DoesNotMatch(@"\bUnity(Engine|Editor)?\.", File.ReadAllText(Path.Combine(dir, f)));
        }
    }

    [Fact]
    public void BothHostsHaveTheSameFiles() => Assert.Equal(
        Repo.Sources(Path.Combine(Repo.Root, "src", "Py", "Host")),
        Repo.Sources(Path.Combine(Repo.Package, "Runtime", "Py", "Host")));
}
