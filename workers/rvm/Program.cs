using System.Diagnostics;
using RvmSharp;
using RvmSharp.Containers;
using RvmSharp.Operations;

if (args.Length < 2)
{
    Console.Error.WriteLine("Usage: RvmWorker <input.rvm> <output.obj>");
    return 2;
}

var input = Path.GetFullPath(args[0]);
var output = Path.GetFullPath(args[1]);
if (!File.Exists(input))
{
    Console.Error.WriteLine($"RVM file not found: {input}");
    return 3;
}

try
{
    var timer = Stopwatch.StartNew();
    using var stream = File.OpenRead(input);
    var file = RvmParser.ReadRvm(stream);

    var txt = Path.ChangeExtension(input, ".txt");
    if (!File.Exists(txt))
    {
        var alternate = Path.ChangeExtension(input, ".TXT");
        if (File.Exists(alternate)) txt = alternate;
    }
    if (File.Exists(txt))
    {
        file.AttachAttributes(txt);
        Console.Error.WriteLine($"Attached PDMS attributes: {txt}");
    }

    var store = new RvmStore();
    store.RvmFiles.Add(file);

    // Align connected primitives before tessellation so shared boundaries
    // use compatible circumferential samples and do not show internal caps.
    RvmConnect.Connect(store);
    RvmAlign.Align(store);

    Directory.CreateDirectory(Path.GetDirectoryName(output)!);
    RvmObjExporter.ExportToObj(store, 0.05f, output);
    Console.Error.WriteLine($"RVM converted: {file.Model.Name}; elapsed={timer.Elapsed.TotalSeconds:F2}s");
    return 0;
}
catch (Exception error)
{
    Console.Error.WriteLine(error);
    return 10;
}
