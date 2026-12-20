namespace Py.Showcase;

internal sealed record Shape(string Kind, string Color, float[] Size, string Name);
internal sealed record Stage(string Id, string Group, string Title, string Description, string Control, string Recipe, string[] Api, Take[] Takes);

internal sealed class Take(string label, V3 focus, V3 eye, int fps, params string[] meters)
{
    public string Label { get; } = label;
    public float[] Focus { get; } = Point(focus);
    public float[] Eye { get; } = Point(eye);
    public int Fps { get; } = fps;
    public string[] Meters { get; } = meters;
    public List<Shape> Shapes { get; } = [];
    public List<float[][]> Frames { get; } = [];
    public List<float[]> Readings { get; } = [];
    public List<string> Notes { get; } = [];
    public string Result { get; set; } = "";
    readonly List<float[]> state = [];

    static float[] Point(V3 p) => [p.x, p.y, p.z];

    public int Add(string kind, string color, V3 size, string name, V3 position = default)
    {
        Shapes.Add(new Shape(kind, color, Point(size), name));
        state.Add([position.x, position.y, position.z, 0, 0, 0, 1]);
        return Shapes.Count - 1;
    }

    public void Set(int id, Pose pose) => Set(id, pose.pos, pose.rot);
    public void Set(int id, V3 p) => Set(id, p, Q.Identity);
    public void Set(int id, V3 p, Q q) => state[id] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
    public void Link(int id, V3 a, V3 b) => state[id] = [a.x, a.y, a.z, b.x, b.y, b.z];
    public void Hide(int id) => state[id] = [];

    public void Capture(string note, params float[] readings)
    {
        if (readings.Length != Meters.Length || readings.Any(v => !float.IsFinite(v)) ||
            state.Any(a => a.Any(v => !float.IsFinite(v))))
            throw new InvalidOperationException($"Invalid frame {Frames.Count} in {Label}.");
        Frames.Add([.. state]);
        Readings.Add(readings);
        Notes.Add(note);
    }
}
