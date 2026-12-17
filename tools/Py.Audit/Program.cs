using System.Text;
using System.Text.RegularExpressions;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;

namespace Py.Audit;

static class Program
{
    static readonly string[] Modules = { "Py", "Py.Character", "Py.Vehicles" };
    static readonly string[] Benches = { "Py.Micro", "Py.Bench", "Py.Character.Bench", "Py.Vehicles.Bench" };
    static readonly string[] Tests = { "Py.Tests", "Py.Character.Tests", "Py.Vehicles.Tests" };
    static readonly SymbolEqualityComparer Eq = SymbolEqualityComparer.Default;

    static readonly CSharpParseOptions Parse = new CSharpParseOptions(LanguageVersion.Preview, preprocessorSymbols: new[]
    {
        "RELEASE", "NET", "NETCOREAPP", "NET5_0_OR_GREATER", "NET6_0_OR_GREATER", "NET7_0_OR_GREATER", "NET8_0_OR_GREATER", "NET9_0_OR_GREATER", "NET10_0_OR_GREATER", "NETCOREAPP3_0_OR_GREATER", "NETCOREAPP3_1_OR_GREATER"
    });

    static readonly CSharpCompilationOptions Options = new CSharpCompilationOptions(OutputKind.DynamicallyLinkedLibrary, allowUnsafe: true, nullableContextOptions: NullableContextOptions.Enable)
        .WithMetadataImportOptions(MetadataImportOptions.All);

    public static int Main(string[] args)
    {
        string root = args.Length > 0 ? Path.GetFullPath(args[0]) : FindRoot();
        string output = args.Length > 1 ? args[1] : Path.Combine(root, "docs", "AUDIT.md");
        var platform = ((string)AppContext.GetData("TRUSTED_PLATFORM_ASSEMBLIES")!).Split(Path.PathSeparator)
            .OrderBy(p => p, StringComparer.Ordinal)
            .Select(p => (MetadataReference)MetadataReference.CreateFromFile(p)).ToList();

        var trees = new List<SyntaxTree>();
        foreach (var m in Modules)
            foreach (var f in SourceFiles(Path.Combine(root, "src", m), null))
                trees.Add(CSharpSyntaxTree.ParseText(File.ReadAllText(f), Parse, f));
        var friends = string.Join("\n", Benches.Concat(Tests).Select(n => $"[assembly: System.Runtime.CompilerServices.InternalsVisibleTo(\"{n}\")]"));
        var py = CSharpCompilation.Create("py", trees.Append(CSharpSyntaxTree.ParseText(friends, Parse, "friends.cs")), platform, Options);
        var graph = new CallGraph(py);

        var api = new List<Api>();
        foreach (var tree in trees)
        {
            var model = py.GetSemanticModel(tree);
            string module = Modules.Last(m => tree.FilePath.Contains(Path.Combine("src", m) + Path.DirectorySeparatorChar));
            foreach (var decl in tree.GetRoot().DescendantNodes().OfType<BaseMethodDeclarationSyntax>())
            {
                if (model.GetDeclaredSymbol(decl) is not IMethodSymbol s || !IsPublicApi(s)) continue;
                if (s.MethodKind is not (MethodKind.Ordinary or MethodKind.UserDefinedOperator or MethodKind.Conversion)) continue;
                if (api.Any(a => Eq.Equals(a.Symbol, s))) continue;
                api.Add(new Api(module, s, decl));
            }
        }

        var canon = new Dictionary<string, IMethodSymbol>();
        foreach (var m in graph.Methods.Concat(api.Select(a => a.Symbol)))
            if (m.GetDocumentationCommentId() is { } id) canon.TryAdd(id, m);
        IMethodSymbol? Canon(IMethodSymbol m) => m.GetDocumentationCommentId() is { } id && canon.TryGetValue(id, out var c) ? c : null;
        var coverage = new Dictionary<IMethodSymbol, List<string>>(Eq);
        var measured = new HashSet<IMethodSymbol>(Eq);
        foreach (var b in Benches)
        {
            var comp = Project(Path.Combine(root, "benchmarks", b), b, platform, py);
            foreach (var (found, label, memory) in BenchCalls(comp, b))
            {
                if (Canon(found) is not { } method) continue;
                if (!coverage.TryGetValue(method, out var list)) coverage[method] = list = new List<string>();
                if (!list.Contains(label)) list.Add(label);
                if (memory) measured.Add(method);
            }
        }

        var allocChecked = new Dictionary<IMethodSymbol, string>(Eq);
        foreach (var t in Tests)
        {
            var comp = Project(Path.Combine(root, "tests", t), t, platform, py);
            foreach (var (found, label) in AllocationTests(comp))
            {
                if (Canon(found) is not { } method) continue;
                foreach (var reached in graph.Closure(method))
                    if (!allocChecked.ContainsKey(reached)) allocChecked[reached] = Eq.Equals(reached, method) ? label : $"{label} via {Name(method)}";
            }
        }

        foreach (var a in api)
        {
            a.Kind = graph.Kind(a.Symbol);
            a.Bench = coverage.TryGetValue(a.Symbol, out var l) ? string.Join("; ", l.Take(2)) + (l.Count > 2 ? $"; +{l.Count - 2} more" : "") : null;
            a.Simd = graph.Simd(a.Symbol);
            string? allocates = graph.Allocates(a.Symbol);
            if (allocChecked.TryGetValue(a.Symbol, out var test)) a.Alloc = "yes: " + test + (allocates != null ? $" (allocates in {allocates} on another path)" : "");
            else if (allocates != null) a.Alloc = "no: " + allocates;
            else if (measured.Contains(a.Symbol)) a.Alloc = "measured";
            else a.Alloc = "unknown";
        }

        File.WriteAllText(output, Render(api, root));
        foreach (var g in api.GroupBy(a => a.Module))
            Console.WriteLine($"{g.Key}: {g.Count(a => a.Counted)} methods, {g.Count(a => a.Counted && a.Bench != null)} benchmarked, {g.Count(a => a.Counted && a.Bench == null)} missing");
        return 0;
    }

    static string FindRoot()
    {
        var d = new DirectoryInfo(Directory.GetCurrentDirectory());
        while (d != null && !File.Exists(Path.Combine(d.FullName, "py.slnx"))) d = d.Parent;
        return d?.FullName ?? throw new DirectoryNotFoundException("py.slnx");
    }

    static bool IsPublicApi(ISymbol s)
    {
        for (var x = s; x != null && x is not INamespaceSymbol; x = x.ContainingSymbol)
            if (x.DeclaredAccessibility != Accessibility.Public) return false;
        return true;
    }

    static IEnumerable<string> SourceFiles(string dir, string? project)
    {
        foreach (var f in Directory.EnumerateFiles(dir, "*.cs", SearchOption.AllDirectories).OrderBy(f => f, StringComparer.Ordinal))
        {
            var rel = Path.GetRelativePath(dir, f).Replace('\\', '/');
            if (rel.StartsWith("bin/") || rel.StartsWith("obj/")) continue;
            yield return f;
        }
        if (project == null) yield break;
        var obj = Path.Combine(dir, "obj", "Release", "net10.0");
        if (Directory.Exists(obj))
            foreach (var f in Directory.EnumerateFiles(obj, "*.GlobalUsings.g.cs")) yield return f;
        var csproj = File.ReadAllText(Path.Combine(dir, project + ".csproj"));
        foreach (Match m in Regex.Matches(csproj, "<Compile Include=\"([^\"]+)\""))
        {
            var pattern = m.Groups[1].Value.Replace('\\', '/');
            var folder = Path.GetFullPath(Path.Combine(dir, Path.GetDirectoryName(pattern)!));
            foreach (var f in Directory.EnumerateFiles(folder, Path.GetFileName(pattern)).OrderBy(f => f, StringComparer.Ordinal)) yield return f;
        }
    }

    static CSharpCompilation Project(string dir, string name, List<MetadataReference> platform, CSharpCompilation py)
    {
        var bin = Path.Combine(dir, "bin", "Release", "net10.0");
        if (!Directory.Exists(bin)) throw new DirectoryNotFoundException($"{bin}: run dotnet build py.slnx -c Release first");
        var names = new HashSet<string>(platform.Select(r => Path.GetFileName(((PortableExecutableReference)r).FilePath!)), StringComparer.OrdinalIgnoreCase);
        var refs = new List<MetadataReference>(platform) { py.ToMetadataReference() };
        foreach (var dll in Directory.EnumerateFiles(bin, "*.dll").OrderBy(f => f, StringComparer.Ordinal))
        {
            var file = Path.GetFileName(dll);
            if (file.StartsWith("Py", StringComparison.Ordinal) || names.Contains(file)) continue;
            refs.Add(MetadataReference.CreateFromFile(dll));
        }
        var trees = SourceFiles(dir, name).Select(f => CSharpSyntaxTree.ParseText(File.ReadAllText(f), Parse, f));
        return CSharpCompilation.Create(name, trees, refs, Options.WithOutputKind(OutputKind.ConsoleApplication));
    }

    static IMethodSymbol? Bind(SemanticModel model, SyntaxNode node)
    {
        var info = model.GetSymbolInfo(node);
        var s = info.Symbol ?? info.CandidateSymbols.FirstOrDefault();
        return s switch
        {
            IMethodSymbol m => (m.ReducedFrom ?? m).OriginalDefinition,
            _ => null
        };
    }

    static IEnumerable<SyntaxNode> CallSites(SyntaxNode body) => body.DescendantNodesAndSelf()
        .Where(n => n is InvocationExpressionSyntax or BaseObjectCreationExpressionSyntax or AssignmentExpressionSyntax or BinaryExpressionSyntax or PrefixUnaryExpressionSyntax);

    static bool HasAttribute(ISymbol m, string name) => m.GetAttributes().Any(a => a.AttributeClass?.Name == name + "Attribute" || a.AttributeClass?.Name == name);

    static SyntaxNode? BodyOf(SyntaxNode d) => d switch
    {
        BaseMethodDeclarationSyntax m => (SyntaxNode?)m.Body ?? m.ExpressionBody,
        LocalFunctionStatementSyntax l => (SyntaxNode?)l.Body ?? l.ExpressionBody,
        _ => null
    };

    static Dictionary<IMethodSymbol, (SyntaxNode Body, SemanticModel Model)> Bodies(CSharpCompilation comp)
    {
        var local = new Dictionary<IMethodSymbol, (SyntaxNode Body, SemanticModel Model)>(Eq);
        foreach (var tree in comp.SyntaxTrees)
        {
            var model = comp.GetSemanticModel(tree);
            foreach (var d in tree.GetRoot().DescendantNodes().Where(n => n is BaseMethodDeclarationSyntax or LocalFunctionStatementSyntax))
                if (model.GetDeclaredSymbol(d) is IMethodSymbol s && BodyOf(d) is { } b) local[s.OriginalDefinition] = (b, model);
        }
        return local;
    }

    static IEnumerable<IMethodSymbol> Reach(List<SyntaxNode> sites, SemanticModel model, Dictionary<IMethodSymbol, (SyntaxNode Body, SemanticModel Model)> local)
    {
        var seen = new HashSet<IMethodSymbol>(Eq);
        var work = new Stack<(List<SyntaxNode>, SemanticModel)>();
        work.Push((sites, model));
        while (work.Count > 0)
        {
            var (nodes, m) = work.Pop();
            foreach (var n in nodes)
            {
                var target = Bind(m, n);
                if (target == null || !seen.Add(target)) continue;
                if (local.TryGetValue(target, out var next))
                {
                    if (!HasAttribute(target, "Benchmark") && !HasAttribute(target, "Fact")) work.Push((CallSites(next.Body).ToList(), next.Model));
                    continue;
                }
                yield return target;
            }
        }
    }

    static IEnumerable<(IMethodSymbol Method, string Label, bool Memory)> BenchCalls(CSharpCompilation comp, string project)
    {
        bool bdn = comp.SyntaxTrees.Any(t => t.ToString().Contains("BenchmarkDotNet.Attributes"));
        var local = Bodies(comp);
        foreach (var (s, (body, model)) in local)
        {
            var type = s.ContainingType;
            List<SyntaxNode> sites;
            bool memory;
            if (bdn)
            {
                if (!HasAttribute(s, "Benchmark")) continue;
                sites = CallSites(body).ToList();
                memory = HasAttribute(type, "MemoryDiagnoser");
            }
            else if (s.Name == "Run" && type.AllInterfaces.Any(i => i.Name == "IOp"))
            {
                sites = CallSites(body).ToList();
                memory = body.SyntaxTree.ToString().Contains("GetAllocatedBytesForCurrentThread");
            }
            else
            {
                var marks = body.DescendantNodes().OfType<MemberAccessExpressionSyntax>()
                    .Where(ma => ma.Name.Identifier.Text is "GetTimestamp" or "Restart" or "StartNew" or "Stop" or "Elapsed")
                    .Select(ma => ma.SpanStart).OrderBy(x => x).ToArray();
                if (marks.Length < 2) continue;
                sites = CallSites(body).Where(n => n.SpanStart > marks[0] && n.SpanStart < marks[^1]).ToList();
                memory = body.SyntaxTree.ToString().Contains("GetAllocatedBytesForCurrentThread");
            }
            string label = $"{project}: {type.Name}.{s.Name}";
            foreach (var target in Reach(sites, model, local)) yield return (target, label, memory);
        }
    }

    static IEnumerable<(IMethodSymbol Method, string Label)> AllocationTests(CSharpCompilation comp)
    {
        var local = Bodies(comp);
        foreach (var (s, (body, model)) in local)
        {
            var marks = body.DescendantNodes().OfType<InvocationExpressionSyntax>()
                .Where(i => i.Expression.ToString() is var e && (e.EndsWith("GetAllocatedBytesForCurrentThread") || e.EndsWith("GetTotalAllocatedBytes"))).Select(i => i.SpanStart).OrderBy(x => x).ToArray();
            if (marks.Length < 2 || !body.ToString().Contains("Assert")) continue;
            string label = $"{comp.AssemblyName}: {s.ContainingType.Name}.{s.Name}";
            var sites = CallSites(body).Where(n => n.SpanStart > marks[0] && n.SpanStart < marks[^1]).ToList();
            foreach (var target in Reach(sites, model, local)) yield return (target, label);
        }
    }

    public static string Name(IMethodSymbol m) => $"{m.ContainingType.Name}.{(m.MethodKind is MethodKind.UserDefinedOperator or MethodKind.Conversion ? "operator " + m.Name.Replace("op_", "") : m.Name)}";

    static string Signature(IMethodSymbol m)
    {
        var ps = string.Join(", ", m.Parameters.Select(p => (p.RefKind switch { RefKind.Ref => "ref ", RefKind.Out => "out ", RefKind.In => "in ", _ => "" }) + p.Type.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat)));
        string generic = m.TypeParameters.Length > 0 ? "<" + string.Join(", ", m.TypeParameters.Select(t => t.Name)) + ">" : "";
        return $"{Name(m)}{generic}({ps})";
    }

    static string Render(List<Api> api, string root)
    {
        var sb = new StringBuilder();
        sb.AppendLine("# Public method audit");
        sb.AppendLine();
        sb.AppendLine("Generated by `dotnet run -c Release --project tools/Py.Audit` after `dotnet build py.slnx -c Release`. Do not edit by hand: change the code or the tool and run it again.");
        sb.AppendLine();
        sb.AppendLine("Rules the tool applies (Roslyn with bound symbols, so overloads and generic methods are told apart):");
        sb.AppendLine();
        sb.AppendLine("- Listed: every public ordinary method, operator and conversion of every public type in `src/Py`, `src/Py.Character`, `src/Py.Vehicles`; constructors and property accessors are not listed. Interface members and `Equals(object)`, `GetHashCode`, `ToString` overrides are listed but not counted.");
        sb.AppendLine("- Kind: `kernel` is a static method that reads no mutable static field; `static, reads X` names the mutable static it reads; `wrapper -> K.M` is an instance method that calls static method `M` of static class `K` directly (Kernels classes first); `instance` is any other instance method.");
        sb.AppendLine("- Benchmark: a direct call from a `[Benchmark]` method (BenchmarkDotNet projects, helpers inside the bench project followed), from an `IOp.Run` method, or between the first and last timing mark (`GetTimestamp`, `Restart`, `StartNew`, `Stop`, `Elapsed`) of a method in a scenario bench. Operators used in timed code count. Calls made by py itself do not count: a method reached only through `World.Step` is MISSING.");
        sb.AppendLine("- Alloc-free: `yes` when a test asserts on `GC.GetAllocatedBytesForCurrentThread` or `GC.GetTotalAllocatedBytes` around code that reaches the method (test helpers and py's static call graph followed; interface and generic dispatch is not followed, and a branch the test never takes is reachable but not proven); `no` when the method or a py method it reaches creates a managed object, array, lambda or interpolated string outside a `throw`; `measured` when a covering bench reports allocations (`[MemoryDiagnoser]` or a scenario bench that prints them) but no test asserts it; `unknown` otherwise.");
        sb.AppendLine("- SIMD: `yes` when the method itself uses `System.Runtime.Intrinsics`, `via X` when a py method it reaches does, `no` otherwise.");
        sb.AppendLine();
        sb.AppendLine("## Totals");
        sb.AppendLine();
        sb.AppendLine("| Module | Types | Methods | Kernels | Wrappers | Benchmarked | Missing | Alloc yes | Alloc no | Alloc measured | Alloc unknown | SIMD |");
        sb.AppendLine("|---|---|---|---|---|---|---|---|---|---|---|---|");
        var groups = api.GroupBy(a => a.Module).Select(g => (g.Key, g.ToList())).Append(("all", api));
        foreach (var (key, list) in groups)
        {
            var c = list.Where(a => a.Counted).ToList();
            sb.AppendLine($"| {key} | {list.Select(a => a.Symbol.ContainingType).Distinct(Eq).Count()} | {c.Count} | {c.Count(a => a.Kind == "kernel")} | {c.Count(a => a.Kind.StartsWith("wrapper"))} | {c.Count(a => a.Bench != null)} | {c.Count(a => a.Bench == null)} | {c.Count(a => a.Alloc.StartsWith("yes"))} | {c.Count(a => a.Alloc.StartsWith("no"))} | {c.Count(a => a.Alloc == "measured")} | {c.Count(a => a.Alloc == "unknown")} | {c.Count(a => a.Simd != "no")} |");
        }
        foreach (var g in api.GroupBy(a => a.Module))
        {
            sb.AppendLine();
            sb.AppendLine($"## {g.Key}");
            foreach (var t in g.GroupBy(a => a.Symbol.ContainingType.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat)).OrderBy(t => t.Key, StringComparer.Ordinal))
            {
                var files = t.Select(a => Path.GetRelativePath(root, a.Decl.SyntaxTree.FilePath).Replace('\\', '/')).Distinct().OrderBy(f => f, StringComparer.Ordinal);
                sb.AppendLine();
                sb.AppendLine($"### {t.Key} ({string.Join(", ", files.Select(f => $"`{f}`"))})");
                sb.AppendLine();
                sb.AppendLine("| Method | Kind | Benchmark | Alloc-free | SIMD |");
                sb.AppendLine("|---|---|---|---|---|");
                foreach (var a in t.OrderBy(a => a.Decl.SyntaxTree.FilePath, StringComparer.Ordinal).ThenBy(a => a.Decl.SpanStart))
                    sb.AppendLine($"| `{Signature(a.Symbol).Replace("|", "\\|")}` | {a.Kind} | {(a.Counted ? a.Bench ?? "MISSING" : "not counted")} | {a.Alloc} | {a.Simd} |");
            }
        }
        return sb.ToString();
    }
}

sealed class Api
{
    public Api(string module, IMethodSymbol symbol, BaseMethodDeclarationSyntax decl)
    {
        Module = module;
        Symbol = symbol;
        Decl = decl;
        Counted = symbol.ContainingType.TypeKind != TypeKind.Interface && !(symbol.IsOverride && symbol.Name is "Equals" or "GetHashCode" or "ToString");
    }

    public string Module { get; }
    public IMethodSymbol Symbol { get; }
    public BaseMethodDeclarationSyntax Decl { get; }
    public bool Counted { get; }
    public string Kind { get; set; } = "";
    public string? Bench { get; set; }
    public string Alloc { get; set; } = "";
    public string Simd { get; set; } = "";
}

sealed class CallGraph
{
    static readonly SymbolEqualityComparer Eq = SymbolEqualityComparer.Default;
    readonly Dictionary<IMethodSymbol, Node> nodes = new(Eq);

    sealed class Node
    {
        public readonly List<IMethodSymbol> Calls = new();
        public string? MutableStatic;
        public string? Allocation;
        public bool Simd;
    }

    public CallGraph(CSharpCompilation py)
    {
        foreach (var tree in py.SyntaxTrees)
        {
            var model = py.GetSemanticModel(tree);
            foreach (var decl in tree.GetRoot().DescendantNodes().Where(n => n is BaseMethodDeclarationSyntax or AccessorDeclarationSyntax or LocalFunctionStatementSyntax or PropertyDeclarationSyntax or IndexerDeclarationSyntax))
            {
                SyntaxNode? body;
                ISymbol? declared = model.GetDeclaredSymbol(decl);
                IMethodSymbol? s = declared as IMethodSymbol;
                switch (decl)
                {
                    case BaseMethodDeclarationSyntax m: body = (SyntaxNode?)m.Body ?? m.ExpressionBody; break;
                    case AccessorDeclarationSyntax a: body = (SyntaxNode?)a.Body ?? a.ExpressionBody; break;
                    case LocalFunctionStatementSyntax l: body = (SyntaxNode?)l.Body ?? l.ExpressionBody; break;
                    case BasePropertyDeclarationSyntax p when p is PropertyDeclarationSyntax { ExpressionBody: { } e }:
                        body = e;
                        s = (declared as IPropertySymbol)?.GetMethod;
                        break;
                    case IndexerDeclarationSyntax { ExpressionBody: { } ie }:
                        body = ie;
                        s = (declared as IPropertySymbol)?.GetMethod;
                        break;
                    default: body = null; break;
                }
                if (body == null || s == null) continue;
                var node = Get(s.OriginalDefinition);
                foreach (var n in body.DescendantNodesAndSelf())
                {
                    var sym = model.GetSymbolInfo(n).Symbol;
                    if (sym is IMethodSymbol callee && Eq.Equals(callee.ContainingAssembly, py.Assembly))
                        node.Calls.Add((callee.ReducedFrom ?? callee).OriginalDefinition);
                    if (sym is IPropertySymbol { GetMethod: { } getter } prop && Eq.Equals(prop.ContainingAssembly, py.Assembly))
                        node.Calls.Add(getter.OriginalDefinition);
                    if (sym is IFieldSymbol { IsStatic: true, IsReadOnly: false, IsConst: false } f && node.MutableStatic == null)
                        node.MutableStatic = f.ContainingType.Name + "." + f.Name;
                    var type = sym as INamedTypeSymbol ?? sym?.ContainingType;
                    if (type != null && type.ContainingNamespace.ToDisplayString().StartsWith("System.Runtime.Intrinsics", StringComparison.Ordinal))
                        node.Simd = true;
                    if (node.Allocation == null && IsAllocation(n, model) && !n.AncestorsAndSelf().Any(a => a is ThrowStatementSyntax or ThrowExpressionSyntax))
                        node.Allocation = s.ContainingType.Name + "." + s.Name;
                }
            }
        }
    }

    static bool IsAllocation(SyntaxNode n, SemanticModel model) => n switch
    {
        BaseObjectCreationExpressionSyntax o => model.GetTypeInfo(o).Type is { IsReferenceType: true },
        ArrayCreationExpressionSyntax or ImplicitArrayCreationExpressionSyntax => true,
        InterpolatedStringExpressionSyntax => true,
        LambdaExpressionSyntax or AnonymousMethodExpressionSyntax => true,
        _ => false
    };

    Node Get(IMethodSymbol s)
    {
        if (!nodes.TryGetValue(s, out var n)) nodes[s] = n = new Node();
        return n;
    }

    public IEnumerable<IMethodSymbol> Methods => nodes.Keys;

    public IEnumerable<IMethodSymbol> Closure(IMethodSymbol root)
    {
        var seen = new HashSet<IMethodSymbol>(Eq) { root };
        var work = new Stack<IMethodSymbol>();
        work.Push(root);
        while (work.Count > 0)
        {
            var m = work.Pop();
            yield return m;
            if (!nodes.TryGetValue(m, out var n)) continue;
            foreach (var c in n.Calls)
                if (seen.Add(c)) work.Push(c);
        }
    }

    public string Kind(IMethodSymbol m)
    {
        if (m.ContainingType.TypeKind == TypeKind.Interface) return "interface";
        nodes.TryGetValue(m, out var n);
        if (m.IsStatic) return n?.MutableStatic is { } f ? $"static, reads {f}" : "kernel";
        var kernels = (n?.Calls ?? new List<IMethodSymbol>()).Where(c => c.IsStatic && c.ContainingType.IsStatic).ToList();
        var k = kernels.FirstOrDefault(c => c.ContainingType.Name.Contains("Kernel")) ?? kernels.FirstOrDefault();
        return k != null ? $"wrapper -> {k.ContainingType.Name}.{k.Name}" : "instance";
    }

    public string Simd(IMethodSymbol m)
    {
        if (nodes.TryGetValue(m, out var own) && own.Simd) return "yes";
        foreach (var c in Closure(m))
            if (nodes.TryGetValue(c, out var n) && n.Simd) return $"via {c.ContainingType.Name}.{c.Name}";
        return "no";
    }

    public string? Allocates(IMethodSymbol m)
    {
        foreach (var c in Closure(m))
            if (nodes.TryGetValue(c, out var n) && n.Allocation != null) return n.Allocation;
        return null;
    }
}
