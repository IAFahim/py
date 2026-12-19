using System.Text;
using Xunit;

namespace Py.Examples;

public class GuideSyncTests
{
    static string Root()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !File.Exists(Path.Combine(dir.FullName, "py.slnx"))) dir = dir.Parent;
        Assert.NotNull(dir);
        return dir!.FullName;
    }

    static string Flatten(IEnumerable<string> lines)
    {
        var sb = new StringBuilder();
        foreach (var line in lines)
        {
            var t = line.Trim();
            if (t.Length == 0) continue;
            sb.Append(t).Append('\n');
        }

        return sb.ToString();
    }

    static List<string> Snippets(string markdown)
    {
        var found = new List<string>();
        var lines = markdown.Split('\n');
        List<string>? open = null;
        foreach (var raw in lines)
        {
            var line = raw.TrimEnd('\r');
            if (open == null)
            {
                if (line.Trim() == "```csharp") open = new List<string>();
                continue;
            }

            if (line.Trim() == "```")
            {
                found.Add(Flatten(open));
                open = null;
                continue;
            }

            open.Add(line);
        }

        Assert.Null(open);
        return found;
    }

    [Fact]
    public void EveryGuideSnippetIsCopiedFromTheCompiledExamples()
    {
        string root = Root();
        string guide = File.ReadAllText(Path.Combine(root, "docs", "MULTIPLAYER.md"));
        var sources = new List<string>();
        foreach (var file in Directory.GetFiles(Path.Combine(root, "tests", "Py.Examples"), "*.cs"))
            sources.Add(Flatten(File.ReadAllLines(file)));
        var snippets = Snippets(guide);
        Assert.True(snippets.Count >= 15, $"only {snippets.Count} snippets");
        for (int i = 0; i < snippets.Count; i++)
        {
            bool copied = false;
            foreach (var s in sources) copied |= s.Contains(snippets[i], StringComparison.Ordinal);
            Assert.True(copied, $"snippet {i + 1} is not in tests/Py.Examples:\n{snippets[i]}");
        }
    }
}
