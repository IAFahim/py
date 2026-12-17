using System;
using System.IO;

namespace Py.Golden
{
    public static class Program
    {
        public static int Main(string[] args)
        {
            int workers = 1;
            int ticks = 0;
            string? only = null;
            string? dir = null;
            for (int i = 0; i < args.Length; i++)
            {
                if (args[i] == "-w") workers = int.Parse(args[++i]);
                else if (args[i] == "-t") ticks = int.Parse(args[++i]);
                else if (args[i] == "-s") only = args[++i];
                else if (args[i] == "-o") dir = args[++i];
            }
            foreach (var name in Scenarios.Names)
            {
                if (only != null && only != name) continue;
                int n = ticks > 0 ? ticks : Scenarios.DefaultTicks(name);
                var text = Scenarios.Format(name, Scenarios.Run(name, n, workers));
                if (dir == null) Console.Write(text);
                else File.WriteAllText(Path.Combine(dir, name + ".txt"), text);
            }
            return 0;
        }
    }
}
