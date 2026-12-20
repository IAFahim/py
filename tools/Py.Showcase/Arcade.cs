namespace Py.Showcase;

internal sealed record Game(string Id, string Title, string Mission, string X, string Y, Func<int, int, int, Round> Play, Func<int, (int X, int Y)> Hint);
internal sealed record Round(Take Film, bool Won, string Feedback);

internal static class Arcade
{
    public const int Levels = 200;

    public static Game[] Games() => [.. ArcadeMove.Build(), .. ArcadeAim.Build(), .. ArcadeForce.Build(), .. ArcadeTiming.Build(), .. ArcadeLab.Build(),
        .. ArcadeTraversal.Build(), .. ArcadeField.Build(), .. ArcadeBalance.Build()];

#if !PY_BROWSER
    public static void Check(Take take)
    {
        if (take.Frames.Count < 2 || take.Fps <= 0 || take.Meters.Length == 0 || take.Shapes.Count == 0 ||
            take.Frames.Count != take.Readings.Count || take.Notes.Count != take.Frames.Count ||
            take.Frames.Any(frame => frame.Length != take.Shapes.Count) ||
            take.Shapes.Any(shape => shape.Size.Any(v => !float.IsFinite(v) || v < 0)))
            throw new InvalidOperationException($"Malformed recording in {take.Label}.");
    }

    static (int X, int Y, Round Try) FindMiss(Game game, int level)
    {
        ReadOnlySpan<(int, int)> corners = [(0, 0), (100, 100), (0, 100), (100, 0)];
        foreach (var (x, y) in corners)
        {
            var attempt = game.Play(level, x, y);
            Check(attempt.Film);
            if (!attempt.Won) return (x, y, attempt);
        }
        throw new InvalidOperationException($"{game.Id} {level} accepts every corner");
    }

    static string Csv(string text) => "\"" + text.Replace("\"", "\"\"") + "\"";

    public static void Verify(Game game, TextWriter? report = null)
    {
        var layouts = new HashSet<string>();
        for (int level = 1; level <= Levels; level++)
        {
            var (x, y) = game.Hint(level);
            if ((uint)x > 100 || (uint)y > 100) throw new InvalidOperationException($"{game.Id} {level} controls out of range");
            var win = game.Play(level, x, y);
            Check(win.Film);
            if (!win.Won) throw new InvalidOperationException($"{game.Id} {level} failed at {x}, {y}. {win.Feedback}");
            var (u, v, miss) = FindMiss(game, level);
            report?.WriteLine($"{game.Id},{level},{Csv(game.X)},{Csv(game.Y)},{x},{y},{win.Film.Frames.Count},{Csv(win.Feedback)},{u},{v},{miss.Film.Frames.Count},{Csv(miss.Feedback)}");
            layouts.Add(System.Text.Json.JsonSerializer.Serialize(new { win.Film.Shapes, Start = win.Film.Frames[0] }));
        }
        if (layouts.Count != Levels) throw new InvalidOperationException($"{game.Id} has duplicate layouts");
        Console.WriteLine($"{game.Title}    {Levels} winning inputs    {Levels} misses    {layouts.Count} opening layouts");
    }
#endif
}
