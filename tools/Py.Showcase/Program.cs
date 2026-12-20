using System.Globalization;
using System.Text.Json;
using Py.Showcase;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
var json = new JsonSerializerOptions(JsonSerializerDefaults.Web);
var games = Arcade.Games();
Stage[] stages = [.. Lab.Build(), .. Motion.Build(), .. Dynamics.Build()];
if (stages.Select(s => s.Id).Concat(games.Select(g => g.Id)).Distinct().Count() != stages.Length + games.Length)
    throw new InvalidOperationException("Duplicate scene name");
foreach (var stage in stages)
{
    if (stage.Takes.Length < 2 || stage.Takes.Select(t => t.Label).Distinct().Count() != stage.Takes.Length)
        throw new InvalidOperationException(stage.Title);
    foreach (var t in stage.Takes) Arcade.Check(t);
    if (stage.Takes.Select(t => JsonSerializer.Serialize(t.Readings)).Distinct().Count() < 2)
        throw new InvalidOperationException($"{stage.Id} has no measurable change");
}
if (args is ["verify"] or ["report"])
{
    using var report = args[0] == "report" ? new StringWriter() : null;
    report?.WriteLine("game,level,control_x,control_y,win_x,win_y,win_frames,win_result,miss_x,miss_y,miss_frames,miss_result");
    var takes = stages.SelectMany(s => s.Takes).ToList();
    Console.WriteLine($"{stages.Length} experiments    {takes.Count} takes    {takes.Sum(t => t.Frames.Count)} frames");
    foreach (var game in games) Arcade.Verify(game, report);
    if (Py.PyMemory.Live != 0) throw new InvalidOperationException($"Native memory remaining: {Py.PyMemory.Live}");
    if (report != null)
    {
        Directory.CreateDirectory("dist");
        File.WriteAllText(Path.Combine("dist", "Solutions.csv"), report.ToString());
    }
}
else if (args is ["record", var filename])
{
    using var file = File.Create(filename);
    JsonSerializer.Serialize(file, new { stages, games = games.Select(g => new { g.Id, g.Title, g.Mission, g.X, g.Y }), levels = Arcade.Levels }, json);
}
else
{
    Console.Error.WriteLine("Usage: Py.Showcase verify | report | record <json>");
    Environment.ExitCode = 1;
}
