using System.Runtime.InteropServices.JavaScript;
using System.Runtime.Versioning;
using System.Text.Json;
using System.Text.Json.Serialization;
using Py.Showcase;

[SupportedOSPlatform("browser")]
public static partial class Entry
{
    static readonly Game[] Games = Arcade.Games();

    static void Main() { }

    [JSExport]
    public static string Run(string id, int level, int x, int y)
    {
        if (level is < 1 or > Arcade.Levels) throw new ArgumentOutOfRangeException(nameof(level));
        if (x is < 0 or > 100) throw new ArgumentOutOfRangeException(nameof(x));
        if (y is < 0 or > 100) throw new ArgumentOutOfRangeException(nameof(y));
        var game = Array.Find(Games, g => g.Id == id) ?? throw new ArgumentException("Unknown game", nameof(id));
        var (hintX, hintY) = game.Hint(level);
        var response = new Response(game.Play(level, x, y), new Hint(hintX, hintY));
        return JsonSerializer.Serialize(response, ArcadeJson.Default.Response);
    }
}

internal sealed record Hint(int X, int Y);
internal sealed record Response(Round Round, Hint Hint);

[JsonSourceGenerationOptions(PropertyNamingPolicy = JsonKnownNamingPolicy.CamelCase)]
[JsonSerializable(typeof(Response))]
internal partial class ArcadeJson : JsonSerializerContext { }
