using System.Text.Json;
using Xunit;

namespace Py.Tests;

public class AuthoringExportTests
{
    [Theory]
    [InlineData(6f, 4u, true)]
    [InlineData(8f, 4u, false)]
    [InlineData(6f, 1u, false)]
    public void ExportedScaledLedgeRespectsGeometryAndLayers(float x, uint layer, bool expected)
    {
        using var json = JsonDocument.Parse(File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "ledge.json")));
        var scene = json.RootElement;
        Assert.Equal(1, scene.GetProperty("Version").GetInt32());
        var options = new JsonSerializerOptions { IncludeFields = true };
        var settings = scene.GetProperty("World");
        var world = World.Create(settings.GetProperty("Capacity").GetInt32());
        try
        {
            world.Gravity = settings.GetProperty("Gravity").Deserialize<V3>(options);
            world.SolverIterations = settings.GetProperty("SolverIterations").GetInt32();
            world.Substeps = settings.GetProperty("Substeps").GetInt32();
            var ledge = Assert.Single(scene.GetProperty("Bodies").EnumerateArray());
            Assert.Equal("Ledge", ledge.GetProperty("Id").GetString());
            var body = ledge.GetProperty("Definition");
            Assert.Equal(0, body.GetProperty("Mode").GetInt32());
            Assert.Equal(0, body.GetProperty("Shape").GetInt32());
            var shape = world.Shapes.AddBox(body.GetProperty("Center").Deserialize<V3>(options),
                body.GetProperty("Size").Deserialize<V3>(options), Q.Identity);
            var material = world.AddMaterial(body.GetProperty("Material").Deserialize<Material>(options));
            int id = world.AddStatic(shape, body.GetProperty("Pose").Deserialize<Pose>(options),
                body.GetProperty("Filter").Deserialize<Filter>(options), material);
            world.UpdateBroadphase();
            var ray = new RayInput(new V3(x, 4, 0), new V3(x, -1, 0), new Filter(layer, 2));
            Assert.Equal(expected, world.CastRay(ray, out RayHit hit));
            if (expected)
            {
                Assert.Equal(id, hit.Body);
                Assert.Equal(1.5f, hit.Position.y, 4);
                Assert.Equal(0.25f, world.Materials[hit.Material].Friction);
            }
        }
        finally
        {
            world.Dispose();
        }
    }
}
