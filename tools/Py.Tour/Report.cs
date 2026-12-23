using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;

namespace Py.Tour;

public sealed class Stop
{
    public readonly string Key;
    public readonly string Title;
    public readonly string Story;
    public readonly List<string> Lines = new List<string>();
    public readonly List<(bool Ok, string What)> Checks = new List<(bool, string)>();
    public double Seconds;

    public Stop(string key, string title, string story)
    {
        Key = key;
        Title = title;
        Story = story;
    }

    public void Line(string text) => Lines.Add(text);

    public void Check(bool ok, string what) => Checks.Add((ok, what));

    public int Failed
    {
        get
        {
            int n = 0;
            foreach (var c in Checks) if (!c.Ok) n++;
            return n;
        }
    }
}

public sealed class Report
{
    public readonly List<Stop> Stops = new List<Stop>();
    public readonly bool Quick;
    readonly TextWriter output;

    public Report(TextWriter output, bool quick)
    {
        this.output = output;
        Quick = quick;
    }

    public int Failed
    {
        get
        {
            int n = 0;
            foreach (var s in Stops) n += s.Failed;
            return n;
        }
    }

    public int Passed
    {
        get
        {
            int n = 0;
            foreach (var s in Stops) n += s.Checks.Count - s.Failed;
            return n;
        }
    }

    public void Run(string key, string title, string story, Action<Stop> body)
    {
        var stop = new Stop(key, title, story);
        Stops.Add(stop);
        output.WriteLine();
        output.WriteLine($"{Stops.Count}. {title}");
        output.WriteLine($"   {story}");
        long t0 = Stopwatch.GetTimestamp();
        try
        {
            body(stop);
        }
        catch (Exception e)
        {
            stop.Check(false, $"ran without an exception ({e.GetType().Name}: {e.Message})");
        }

        stop.Seconds = Stopwatch.GetElapsedTime(t0).TotalSeconds;
        foreach (var line in stop.Lines) output.WriteLine($"   {line}");
        foreach (var c in stop.Checks) output.WriteLine($"   {(c.Ok ? "PASS" : "FAIL")}  {c.What}");
        output.Flush();
    }

    public void Header(string text) => output.WriteLine(text);
}
