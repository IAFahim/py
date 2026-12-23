using System;

namespace Py.Tour;

public static class Program
{
    public static int Main(string[] args)
    {
        bool quick = Array.IndexOf(args, "--quick") >= 0;
        string? only = null;
        for (int i = 0; i + 1 < args.Length; i++)
            if (args[i] == "--only") only = args[i + 1];
        var report = Tour.Run(Console.Out, quick, only);
        return report.Failed == 0 ? 0 : 1;
    }
}
