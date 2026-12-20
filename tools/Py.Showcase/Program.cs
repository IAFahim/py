using System.Text.Json;
using Py.Showcase;

var stages = new List<Stage>();
var options = new JsonSerializerOptions(JsonSerializerDefaults.Web);
Console.WriteLine(JsonSerializer.Serialize(stages, options));
