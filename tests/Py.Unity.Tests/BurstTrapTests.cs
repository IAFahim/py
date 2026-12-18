using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using Xunit;

namespace Py.Unity.Tests;

public class BurstTrapTests
{
    static readonly HashSet<string> Silent = new() { "op_OnesComplement", "OnesComplement", "op_Inequality", "NarrowWithSaturation", "Truncate" };

    [Theory]
    [InlineData("Py")]
    [InlineData("Py.Character")]
    [InlineData("Py.Vehicles")]
    public void NoVectorCallThatBurstGetsWrong(string assembly)
    {
        string dll = Path.Combine(Repo.Root, "src", assembly, "bin", Configuration, "net10.0", assembly + ".dll");
        using var pe = new PEReader(File.OpenRead(dll));
        var md = pe.GetMetadataReader();
        var found = new List<string>();
        foreach (var h in md.MemberReferences)
        {
            var m = md.GetMemberReference(h);
            string name = md.GetString(m.Name);
            if (!Silent.Contains(name)) continue;
            string parent = m.Parent.Kind switch
            {
                HandleKind.TypeReference => md.GetString(md.GetTypeReference((TypeReferenceHandle)m.Parent).Name),
                HandleKind.TypeSpecification => "generic",
                _ => ""
            };
            if (parent.StartsWith("Vector") || parent == "generic") found.Add(parent + "." + name);
        }
        Assert.Empty(found);
    }

#if DEBUG
    const string Configuration = "Debug";
#else
    const string Configuration = "Release";
#endif
}
