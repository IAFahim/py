using System.Reflection;
using System.Text.RegularExpressions;
using Xunit;

namespace Py.Unity.Tests;

public class ReferenceTests
{
    static readonly string? Ref = Environment.GetEnvironmentVariable("PY_UNITY_REF");

    static readonly Dictionary<string, string> Keywords = new()
    {
        ["float"] = "Single",
        ["int"] = "Int32",
        ["uint"] = "UInt32",
        ["byte"] = "Byte"
    };

    static string Body(string file, string kind, string name)
    {
        string text = File.ReadAllText(file);
        var m = Regex.Match(text, $@"\b{kind}\s+{Regex.Escape(name)}\b[^{{;]*\{{");
        Assert.True(m.Success, $"{name} not found in {file}");
        int depth = 1, i = m.Index + m.Length, start = i;
        for (; i < text.Length && depth > 0; i++)
        {
            if (text[i] == '{') depth++;
            else if (text[i] == '}') depth--;
        }
        return text[start..(i - 1)];
    }

    static IEnumerable<string> TopLevelLines(string body)
    {
        int depth = 0;
        foreach (var raw in body.Split('\n'))
        {
            string line = raw.Trim();
            if (depth == 0) yield return line;
            depth += line.Count(c => c == '{') - line.Count(c => c == '}');
        }
    }

    static (string Type, string Name)[] SourceFields(string file, string name) => TopLevelLines(Body(file, "struct", name))
        .Select(l => Regex.Match(l, @"^(?:\[[^\]]*\]\s*)*(?:(?:public|internal|private|unsafe)\s+)*([\w\.\*]+)\s+(\w+)\s*(?:;|\{\s*get;\s*(?:(?:private|internal)\s+)?set;\s*\})$"))
        .Where(m => m.Success)
        .Select(m => (Keywords.TryGetValue(m.Groups[1].Value, out var k) ? k : m.Groups[1].Value, m.Groups[2].Value))
        .ToArray();

    static (string Type, string Name)[] StubFields(Type t) => t
        .GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
        .OrderBy(f => f.MetadataToken)
        .Select(f => (f.FieldType.Name, Regex.Replace(f.Name, @"^<(\w+)>k__BackingField$", "$1")))
        .ToArray();

    static string[] SourceEnum(string file, string name) => Body(file, "enum", name)
        .Split('\n')
        .Select(l => l.Trim())
        .Where(l => l.Length > 0 && !l.StartsWith("//"))
        .Select(l => Regex.Replace(l.TrimEnd(','), @"\s+", " "))
        .ToArray();

    static string[] StubEnum(Type t) => Enum.GetNames(t).Zip(Enum.GetValues(t).Cast<object>().Select(Convert.ToInt64), (n, v) => $"{n}={v}").ToArray();

    static long Eval(string init) => init switch
    {
        "byte.MaxValue - 1" => byte.MaxValue - 1,
        _ when init.StartsWith("1 << ") => 1L << int.Parse(init[5..]),
        _ => long.Parse(init)
    };

    static string[] Normalize(string[] lines)
    {
        long next = 0;
        return lines.Select(l =>
        {
            var parts = l.Split('=', 2);
            long v = parts.Length == 2 ? Eval(parts[1].Trim()) : next;
            next = v + 1;
            return $"{parts[0].Trim()}={v}";
        }).ToArray();
    }

    [Fact]
    public void StubsMatchUnitySources()
    {
        if (Ref == null) return;
        string math = Path.Combine(Ref, "com.unity.mathematics", "Unity.Mathematics");
        string physics = Path.Combine(Ref, "com.unity.physics", "Unity.Physics");
        string transforms = Path.Combine(Ref, "com.unity.entities", "Unity.Transforms");
        var cases = new (string File, string Name, Type Stub)[]
        {
            (Path.Combine(math, "float3.gen.cs"), "float3", typeof(global::Unity.Mathematics.float3)),
            (Path.Combine(math, "float4.gen.cs"), "float4", typeof(global::Unity.Mathematics.float4)),
            (Path.Combine(math, "quaternion.cs"), "quaternion", typeof(global::Unity.Mathematics.quaternion)),
            (Path.Combine(math, "rigid_transform.cs"), "RigidTransform", typeof(global::Unity.Mathematics.RigidTransform)),
            (Path.Combine(physics, "Collision", "Filter", "CollisionFilter.cs"), "CollisionFilter", typeof(global::Unity.Physics.CollisionFilter)),
            (Path.Combine(physics, "Dynamics", "Material", "Material.cs"), "Material", typeof(global::Unity.Physics.Material)),
            (Path.Combine(transforms, "LocalTransform.cs"), "LocalTransform", typeof(global::Unity.Transforms.LocalTransform)),
            (Path.Combine(physics, "Base", "Math", "Aabb.cs"), "Aabb", typeof(global::Unity.Physics.Aabb)),
            (Path.Combine(physics, "Collision", "Queries", "Overlap.cs"), "OverlapAabbInput", typeof(global::Unity.Physics.OverlapAabbInput)),
            (Path.Combine(physics, "Collision", "Queries", "Raycast.cs"), "Ray", typeof(global::Unity.Physics.Ray)),
            (Path.Combine(physics, "Collision", "Queries", "Raycast.cs"), "RaycastInput", typeof(global::Unity.Physics.RaycastInput)),
            (Path.Combine(physics, "Collision", "Queries", "Raycast.cs"), "RaycastHit", typeof(global::Unity.Physics.RaycastHit)),
            (Path.Combine(physics, "Collision", "Queries", "ColliderCast.cs"), "ColliderCastInput", typeof(global::Unity.Physics.ColliderCastInput)),
            (Path.Combine(physics, "Collision", "Queries", "ColliderCast.cs"), "ColliderCastHit", typeof(global::Unity.Physics.ColliderCastHit)),
            (Path.Combine(physics, "Collision", "Queries", "Distance.cs"), "PointDistanceInput", typeof(global::Unity.Physics.PointDistanceInput)),
            (Path.Combine(physics, "Collision", "Queries", "Distance.cs"), "ColliderDistanceInput", typeof(global::Unity.Physics.ColliderDistanceInput)),
            (Path.Combine(physics, "Collision", "Queries", "Distance.cs"), "DistanceHit", typeof(global::Unity.Physics.DistanceHit))
        };
        foreach (var c in cases)
            Assert.Equal(SourceFields(c.File, c.Name), StubFields(c.Stub));
        string material = Path.Combine(physics, "Dynamics", "Material", "Material.cs");
        Assert.Equal(Normalize(SourceEnum(material, "CollisionResponsePolicy")), StubEnum(typeof(global::Unity.Physics.CollisionResponsePolicy)));
        Assert.Equal(Normalize(SourceEnum(material, "CombinePolicy")), StubEnum(typeof(global::Unity.Physics.Material.CombinePolicy)));
        Assert.Equal(Normalize(SourceEnum(material, "MaterialFlags")).Length, Enum.GetNames(typeof(global::Unity.Physics.Material).GetNestedType("MaterialFlags", BindingFlags.NonPublic)!).Length);
    }
}
