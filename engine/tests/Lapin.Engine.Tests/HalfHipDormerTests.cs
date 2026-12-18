using System.Text.Json.Nodes;
using Lapin.Architecture.Roofs;
using Lapin.Geometry;

namespace Lapin.Engine.Tests;

/// <summary>
/// The half-hip dormer: a gable dormer whose gable's top is hipped back into the slope. On a 45° slope rising along +y from
/// z = 0 at y = 0, a dormer 2 m wide at y = 1 (z0 = 1), its cheeks 0.15 m, its sides 60° (ridge at 1.15 + √3 = 2.882), its
/// hip 10° with its foot 0.577 under the ridge (a third of the gable, the default): zf = 2.305.
/// </summary>
public class HalfHipDormerTests
{
    static readonly RoofOpenings.Host Slope = new(0, null!, p => p.Y, new Vec2(1, 0), new Vec2(0, 1), 1.0);

    static RoofOpenings.DormerParts Shape(double? hipHeight = null, double hipPitch = 10, double? windowWidth = null, double? windowHeight = null)
    {
        var o = new JsonObject { ["id"] = "d", ["kind"] = "dormer", ["x"] = 0, ["y"] = 1, ["width"] = 2, ["wallHeight"] = 0.15, ["pitch"] = 60, ["overhang"] = 0.2, ["dormerShape"] = "halfhip", ["hipPitch"] = hipPitch };
        if (hipHeight is { } hh) o["hipHeight"] = hh;
        if (windowWidth is { } ww) o["windowWidth"] = ww;
        if (windowHeight is { } wh) o["windowHeight"] = wh;
        var n = RoofOpening.From(o)!;
        return RoofOpenings.DormerShape(n, Slope, n.At)!;
    }

    const double Zr = 1.15 + 1.7320508075688772, Zf = Zr - 1.7320508075688772 / 3;

    [Fact]
    public void The_front_wall_is_the_gable_cut_level_at_the_hips_foot()
    {
        var d = Shape();
        Assert.Equal(Zf, d.Front.Max(p => p.Z), 9);
        var top = d.Front.Where(p => Math.Abs(p.Z - Zf) < 1e-9).Select(p => p.X).OrderBy(x => x).ToList();
        Assert.Equal(2, top.Count);
        var half = (Zr - Zf) / Math.Tan(Math.PI / 3);
        Assert.Equal(-half, top[0], 9);
        Assert.Equal(half, top[1], 9);
        Assert.All(d.Front, p => Assert.Equal(1, p.Y, 9));
        // The window under the foot.
        Assert.NotNull(d.FrontWindow);
        Assert.True(d.FrontWindow!.Max(p => p.Z) <= Zf - 0.15 + 1e-9);
    }

    [Fact]
    public void Three_planes_over_the_slope_the_hip_meeting_it_on_a_level_line()
    {
        var d = Shape();
        Assert.Equal(3, d.RoofPlanes.Count);
        Assert.All(d.RoofPlanes.SelectMany(p => p), p => Assert.True(p.Z >= p.Y - 1e-9));
        Assert.All(d.RoofPlanes, p => Assert.True(VecMath.NewellNormal(p).Z > 0));
        var hip = d.RoofPlanes.Single(p => p.All(q => Math.Abs(q.Z - (Zf + (q.Y - 1) * Math.Tan(Math.PI / 18))) < 1e-9));
        // Its eave hangs out by the overhang in front of the wall.
        Assert.Equal(0.8, hip.Min(p => p.Y), 9);
        // Its back edge: level, on the slope, short of the ridge.
        var back = hip.Where(p => Math.Abs(p.Z - p.Y) < 1e-9).ToList();
        Assert.Equal(2, back.Count);
        Assert.Equal(back[0].Z, back[1].Z, 9);
        Assert.True(back[0].Z < Zr);
        // The notch lies on the slope, from the front wall back.
        Assert.All(d.Notch, p => Assert.Equal(p.Y, p.Z, 9));
        Assert.Equal(1, d.Notch.Min(p => p.Y), 9);
    }

    [Fact]
    public void A_hip_of_no_height_is_the_gable_dormer()
    {
        var d = Shape(0);
        Assert.Equal(2, d.RoofPlanes.Count);
        Assert.Equal(Zr, d.Front.Max(p => p.Z), 9);
    }

    [Fact]
    public void A_steep_hip_ends_in_a_point_under_the_ridge()
    {
        var d = Shape(hipPitch: 60);
        var hip = d.RoofPlanes.Single(p => p.Min(q => q.Y) < 0.81 && p.Max(q => q.Z) < Zr + 1e-9 && p.Length == 3);
        Assert.Equal(Zr, hip.Max(p => p.Z), 9);
    }

    [Fact]
    public void Its_roof_has_no_horns_and_reaches_back_to_the_top_of_the_roof_under_it()
    {
        var o = new JsonObject { ["id"] = "d", ["kind"] = "dormer", ["x"] = 0, ["y"] = 1, ["width"] = 2, ["wallHeight"] = 0.15, ["pitch"] = 60, ["overhang"] = 0.2, ["dormerShape"] = "halfhip", ["hipPitch"] = 10 };
        var n = RoofOpening.From(o)!;
        const double depth = 0.17, main = 0.25;
        var d = RoofOpenings.DormerShape(n, Slope, n.At, (depth, main))!;
        var (_, roof, _, _) = RoofOpenings.DormerGeometry(new RoofOpenings.Placed(n, Slope, n.At, d.Notch), depth - 0.12, main);
        Assert.Equal(3, roof.Count);
        var tanD = Math.Tan(Math.PI / 3);
        var tanH = Math.Tan(Math.PI / 18);
        // The tops of the three planes, each lifted by its thickness square to it.
        double Top(Vec3 p) => Math.Min(Math.Min(Zr + depth * Math.Sqrt(1 + tanD * tanD) - Math.Abs(p.X) * tanD,
            Zf + depth * Math.Sqrt(1 + tanH * tanH) + (p.Y - 1) * tanH), double.MaxValue);
        var points = roof.SelectMany(s => s.Vertices).ToList();
        Assert.All(points, p => Assert.True(p.Z <= Top(p) + 1e-7, $"{p} stands over the dormer's top ({Top(p)})"));
        // Never under the slope's underside; the hip as far back as its top meets the slope's top (0.25 · √2 over it), short of where its underside would.
        Assert.All(points, p => Assert.True(p.Z >= p.Y - 1e-7));
        var meet = (Zf + depth * Math.Sqrt(1 + tanH * tanH) - tanH - main * Math.Sqrt(2)) / (1 - tanH);
        var hip = roof[2]; // left, right, hip
        Assert.Equal(meet, hip.Vertices.Max(p => p.Y), 6);
        // The notch ends there too: beyond it the roof's covering laps over the dormer's.
        Assert.Equal(meet, d.Notch.Max(p => p.Y), 6);
    }

    [Fact]
    public void Its_window_is_as_wide_and_tall_as_asked_within_what_fits()
    {
        static (double W, double H) Size(Vec3[] w) => (w.Max(p => p.X) - w.Min(p => p.X), w.Max(p => p.Z) - w.Min(p => p.Z));
        var free = Size(Shape().FrontWindow!);
        var asked = Size(Shape(windowWidth: 0.8, windowHeight: 0.6).FrontWindow!);
        Assert.Equal(0.8, asked.W, 9);
        Assert.Equal(0.6, asked.H, 9);
        Assert.Equal(0, Shape(windowWidth: 0.8).FrontWindow!.Average(p => p.X), 9);
        // Larger than fits: as large as fits.
        var big = Size(Shape(windowWidth: 5, windowHeight: 5).FrontWindow!);
        Assert.Equal(free.W, big.W, 9);
        Assert.Equal(free.H, big.H, 9);
        // A lower window may be wider under the rakes: still within them.
        Assert.True(Size(Shape(windowWidth: 5, windowHeight: 0.5).FrontWindow!).W > free.W);
    }
}
