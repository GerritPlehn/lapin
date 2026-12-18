using System.Text.Json.Nodes;
using Lapin.Geometry;
using Lapin.Model;
using Lapin.Platform;

namespace Lapin.Architecture.Roofs;

/// <summary>
/// A roof window, a dormer or a roof cut-out (decision 1155), kept on its roof (<c>openings</c>): where it sits in plan and its
/// sizes (m, degrees); a cut-out's own settings are read from <see cref="Fields"/> (<see cref="RoofCutouts.Spec"/>).
/// </summary>
public sealed record RoofOpening(string Id, string Kind, string Name, Vec2 At, double Width, double Length, string DormerShape, double WallHeight, double Pitch, double Overhang, double Thickness)
{
    public const string Window = "window", Dormer = "dormer", Cutout = "cutout";

    /// <summary>A dormer's roof shapes besides the plain gable: a shed, and a half-hip (its gable's top hipped back into the slope).</summary>
    public const string ShedShape = "shed", HalfHipShape = "halfhip";

    /// <summary>A half-hip dormer's hip: its height from foot to ridge (null: a third of the gable) and its pitch (null: the dormer's).</summary>
    public double? HipHeight => Json.Number(Fields["hipHeight"]);
    public double? HipPitch => Json.Number(Fields["hipPitch"]);

    /// <summary>A dormer's front window as asked (null: as large as fits); never larger than fits, always centred.</summary>
    public double? WindowWidth => Json.Number(Fields["windowWidth"]);
    public double? WindowHeight => Json.Number(Fields["windowHeight"]);

    /// <summary>The opening's entry as the roof keeps it.</summary>
    public JsonObject Fields { get; init; } = new();

    public static RoofOpening? From(JsonNode? n)
    {
        if (n is not JsonObject o || (string?)o["id"] is not { } id) return null;
        var kind = (string?)o["kind"] switch { Dormer => Dormer, Cutout => Cutout, _ => Window };
        var shape = (string?)o["dormerShape"] is ShedShape or HalfHipShape ? (string)o["dormerShape"]! : "gable";
        var shed = shape == ShedShape;
        return new RoofOpening(id, kind, (string?)o["name"] ?? (kind switch { Window => "Roof window", Dormer => "Dormer", _ => "Roof cut-out" }),
            new Vec2(Json.Number(o["x"]) ?? 0, Json.Number(o["y"]) ?? 0),
            Json.Number(o["width"]) ?? (kind switch { Window => 0.78, Dormer => 1.6, _ => RoofCutouts.DefaultWidth }),
            kind == Cutout ? Json.Number(o["depth"]) ?? RoofCutouts.DefaultDepth : Json.Number(o["length"]) ?? 1.18,
            shape,Json.Number(o["wallHeight"]) ?? 1.2, Json.Number(o["pitch"]) ?? (shed ? 15 : 40),
            Json.Number(o["overhang"]) ?? 0.2, Json.Number(o["thickness"]) ?? 0.15) { Fields = o };
    }
}

/// <summary>
/// Openings a roof hosts (BubbleBIM Pro's, ported): roof windows (a hole in a
/// slope, a frame and a pane) and dormers (a front wall with its window, two
/// cheeks, their own small roof meeting the slope in exact valleys, and the
/// notch they cut). Each sits on the plane under its plan point; everything is
/// built in that plane's frame: along the eave (D) and up the slope (N, in plan).
/// </summary>
public static class RoofOpenings
{
    /// <summary>A plane's frame: z over the plan, the eave direction, the inward (up-slope) plan direction, its tangent.</summary>
    public sealed record Host(int PlaneIndex, RoofPlane Plane, Func<Vec2, double> Z, Vec2 D, Vec2 N, double Tan)
    {
        public Vec3 At(Vec2 c, double along, double up) { var p = c + D * along + N * up; return p.At(Z(p)); }
    }

    /// <summary>
    /// An opening placed on its plane: the hole it cuts (on the plane, counter-clockwise in plan); a cut-out's layout with it
    /// (<see cref="Cutout"/>), a cut-out at the eave a notch in the plane's outline rather than a hole in it (<see cref="Notch"/>).
    /// </summary>
    public sealed record Placed(RoofOpening Opening, Host Host, Vec2 Center, IReadOnlyList<Vec3> Hole)
    {
        public RoofCutouts.Layout? Cutout { get; init; }
        public bool Notch => Cutout?.AtEave == true;
    }

    public static List<RoofOpening> Of(Entity roof) =>
        (roof.Attrs["openings"] as JsonArray)?.Select(RoofOpening.From).OfType<RoofOpening>().ToList() ?? [];

    public static Host? HostAt(RoofShape s, Vec2 p)
    {
        for (var i = 0; i < s.Planes.Count; i++)
        {
            var pl = s.Planes[i];
            if (!Polygon2.Contains(pl.Points.Select(q => q.Xy).ToList(), p)) continue;
            var a = s.Outline[pl.Edge]; var b = s.Outline[(pl.Edge + 1) % s.Outline.Count];
            var d = (b - a).Normalized();
            return new Host(i, pl, RoofSolver.PlaneZ(pl.Points), d, d.Perp, Math.Tan(pl.Pitch * Math.PI / 180));
        }
        return null;
    }

    /// <summary>The roof's openings that fit, each with its hole; the others are reported.</summary>
    public static List<Placed> Place(Entity roof, RoofShape s, IModelView m, List<string> diags)
    {
        var o = new List<Placed>();
        Roof.Resolved? resolved = null;
        foreach (var n in Of(roof))
        {
            var host = HostAt(s, n.At);
            if (host == null) { diags.Add($"„{n.Name}” lies on no slope of the roof."); continue; }
            if (n.Kind == RoofOpening.Cutout)
            {
                resolved ??= Roof.Resolve(roof, m);
                if (resolved == null) continue;
                if (RoofCutouts.Place(n, host, resolved, m, diags) is not { } cut) continue;
                if (o.Any(x => x.Host.PlaneIndex == host.PlaneIndex && Overlap(x.Hole, cut.Hole))) { diags.Add($"„{n.Name}” overlaps another opening."); continue; }
                o.Add(cut);
                continue;
            }
            // A half-hip dormer's notch ends where its roof's top meets this roof's (its hip may be flatter): the band thicknesses.
            (double, double)? band = null;
            if (n.DormerShape == RoofOpening.HalfHipShape && (resolved ??= Roof.Resolve(roof, m)) is { } rr)
                band = (rr.Covering.Thickness + DormerRoofDepth, rr.Framed ? rr.StructureDepth + rr.Covering.Thickness : rr.Thickness);
            var hole = n.Kind == RoofOpening.Window ? WindowHole(n, host, n.At) : DormerShape(n, host, n.At, band)?.Notch;
            if (hole == null) { diags.Add($"„{n.Name}”: the dormer is taller than the slope it sits on."); continue; }
            var plan = host.Plane.Points.Select(q => q.Xy).ToList();
            var inset = Polygon2.Offset(Polygon2.EnsureCcw(plan).ToList(), plan.Select(_ => -0.15).ToArray());
            if (hole.Any(q => !Polygon2.Contains(inset, q.Xy))) { diags.Add($"„{n.Name}” does not fit on the slope (at least 150 mm from its edges)."); continue; }
            if (o.Any(x => x.Host.PlaneIndex == host.PlaneIndex && Overlap(x.Hole, hole))) { diags.Add($"„{n.Name}” overlaps another opening."); continue; }
            o.Add(new Placed(n, host, n.At, hole));
        }
        return o;
    }

    internal static bool Overlap(IReadOnlyList<Vec3> a, IReadOnlyList<Vec3> b)
    {
        var (pa, pb) = (a.Select(p => p.Xy).ToList(), b.Select(p => p.Xy).ToList());
        return pa.Any(p => Polygon2.Contains(pb, p)) || pb.Any(p => Polygon2.Contains(pa, p));
    }

    internal static double Area(IReadOnlyList<Vec3> p) => VecMath.NewellNormal(p).Length;

    // ─── Roof windows ──────────────────────────────────────────────────────

    /// <summary>The hole: width along the eave, length up the slope (measured on the slope), centred on the plan point.</summary>
    static Vec3[] WindowHole(RoofOpening n, Host h, Vec2 c)
    {
        var up = n.Length / 2 * Math.Cos(Math.Atan(h.Tan));
        return [h.At(c, -n.Width / 2, -up), h.At(c, n.Width / 2, -up), h.At(c, n.Width / 2, up), h.At(c, -n.Width / 2, up)];
    }

    /// <summary>A roof window: a frame standing on the covering round its hole, and its pane.</summary>
    public static (List<Solid> Frame, List<Solid> Glass, PlanItem Plan) WindowGeometry(Placed p, double coverTop)
    {
        var frameSolids = new List<Solid>();
        var glass = new List<Solid>();
        var nrm = VecMath.NewellNormal(p.Hole.ToList()).Normalized();
        if (nrm.Z < 0) nrm = -nrm;
        // Lifted vertically onto the covering, like the covering itself.
        var lift = new Vec3(0, 0, coverTop / nrm.Z);
        var ring = p.Hole.Select(q => q + lift).ToList();
        const double curb = 0.12, frame = 0.07;
        for (var i = 0; i < 4; i++)
        {
            var (a, b) = (ring[i], ring[(i + 1) % 4]);
            var inward = Vec3.Cross(nrm, b - a).Normalized();
            if (Prism.SweepBox(a + nrm * (curb / 2) + inward * (frame / 2), b + nrm * (curb / 2) + inward * (frame / 2), frame, curb, "frame") is { } bar) frameSolids.Add(bar);
        }
        var pane = ring.Select((q, i) => q + nrm * (curb * 0.8) + (ring[(i + 2) % 4] - q).Normalized() * frame).ToArray();
        if (Prism.Extrude(pane, null, nrm * 0.02, "glass") is { } g) glass.Add(g);
        return (frameSolids, glass, new PlanItem("overhead", true, p.Hole.Select(q => q.Xy).ToArray()));
    }

    // ─── Dormers ───────────────────────────────────────────────────────────

    /// <summary>A dormer resolved in its host plane's frame (u along the eave, s up the slope in plan, from the front wall).</summary>
    public sealed record DormerParts(Vec3[] Notch, List<Vec3[]> RoofPlanes, Vec3[] Front, Vec3[] CheekL, Vec3[] CheekR, Vec3[]? FrontWindow, double Thickness);

    /// <summary>A dormer's roof: its covering's thickness and this much more (its boards and battens).</summary>
    public const double DormerRoofDepth = 0.12;

    /// <param name="band">A half-hip dormer's roof thickness and that of the roof it stands on, square to their planes: its notch
    /// then ends where the two tops meet (<see cref="HalfHipRoof"/>).</param>
    public static DormerParts? DormerShape(RoofOpening n, Host h, Vec2 c, (double Depth, double MainDepth)? band = null)
    {
        var w = n.Width;
        var hw = n.WallHeight;           // the front wall above the slope
        var shed = n.DormerShape == "shed";
        var pd = n.Pitch * Math.PI / 180;
        var o = n.Overhang;
        var t = n.Thickness;
        var tanD = Math.Tan(pd);
        var z0 = h.Z(c);
        var ze = z0 + hw;
        Vec3 P(double u, double s, double z) { var q = c + h.D * u + h.N * s; return q.At(z); }
        var front = new List<Vec3> { P(-w / 2, 0, z0), P(w / 2, 0, z0) };
        // The slope reaches the dormer's eave height this far back:
        var se = hw / h.Tan;
        Vec3[] notch, cheekL, cheekR;
        var planes = new List<Vec3[]>();
        if (shed)
        {
            // One plane rising back from the front eave, flatter than the slope, until it meets it.
            if (tanD >= h.Tan - 1e-3) return null;
            var sm = (hw + o * tanD) / (h.Tan - tanD);
            var zm = z0 + sm * h.Tan;
            double Zs(double s) => ze + s * tanD;
            notch = [P(-w / 2, 0, z0), P(w / 2, 0, z0), P(w / 2, sm, zm), P(-w / 2, sm, zm)];
            planes.Add([P(-w / 2 - o, -o, Zs(-o)), P(w / 2 + o, -o, Zs(-o)), P(w / 2 + o, sm, zm), P(-w / 2 - o, sm, zm)]);
            front.AddRange([P(w / 2, 0, ze), P(-w / 2, 0, ze)]);
            cheekL = [P(-w / 2, 0, z0), P(-w / 2, sm, zm), P(-w / 2, 0, ze)];
            cheekR = [P(w / 2, 0, z0), P(w / 2, 0, ze), P(w / 2, sm, zm)];
        }
        else if (n.DormerShape == RoofOpening.HalfHipShape && HalfHip(n, h, c, z0, ze, band) is { } hh)
            return hh;
        else
        {
            // Two planes from eaves at the walls' tops to a ridge up the slope; each meets the slope in a valley.
            var zr = ze + w / 2 * tanD;
            var sr = (zr - z0) / h.Tan;
            var ze2 = ze - o * tanD;                               // the eave, o outside the cheek
            var se2 = (ze2 - z0) / h.Tan;
            if (se2 <= -o) return null;
            notch = [P(-w / 2, 0, z0), P(w / 2, 0, z0), P(w / 2, se, ze), P(0, sr, zr), P(-w / 2, se, ze)];
            planes.Add([P(-w / 2 - o, -o, ze2), P(0, -o, zr), P(0, sr, zr), P(-w / 2 - o, se2, ze2)]);
            planes.Add([P(w / 2 + o, -o, ze2), P(w / 2 + o, se2, ze2), P(0, sr, zr), P(0, -o, zr)]);
            front.AddRange([P(w / 2, 0, ze), P(0, 0, zr), P(-w / 2, 0, ze)]);
            cheekL = [P(-w / 2, 0, z0), P(-w / 2, se, ze), P(-w / 2, 0, ze)];
            cheekR = [P(w / 2, 0, z0), P(w / 2, 0, ze), P(w / 2, se, ze)];
        }
        // The front window: centred, from 0.15 m over the slope; at most 0.25 m in from the cheeks and 0.15 m under the eave, its
        // width and height as asked within that.
        var wTop = n.WindowHeight is { } wh ? Math.Min(z0 + 0.15 + wh, ze - 0.15) : ze - 0.15;
        var ww = Math.Min(w - 0.5, n.WindowWidth ?? double.MaxValue);
        Vec3[]? win = ww > 0.3 && hw > 0.6 && wTop - z0 - 0.15 > 0.3 ? [P(-ww / 2, 0, z0 + 0.15), P(ww / 2, 0, z0 + 0.15), P(ww / 2, 0, wTop), P(-ww / 2, 0, wTop)] : null;
        return new DormerParts(notch, planes, [.. front], cheekL, cheekR, win, t);
    }

    /// <summary>
    /// A half-hip dormer: the gable dormer's two planes (eaves at the cheeks' tops) and a hip rising back from the front wall's
    /// top at its foot, <c>hipHeight</c> under the gable's ridge. The dormer's roof is the lowest of the three planes wherever it
    /// stands over the slope, so the hip meets the side planes in true hip lines and each plane meets the slope in a valley; a
    /// hip flatter than the slope runs into it along a level line before the ridge. Null for a hip of no height (a plain gable).
    /// </summary>
    static DormerParts? HalfHip(RoofOpening n, Host h, Vec2 c, double z0, double ze, (double Depth, double MainDepth)? band)
    {
        if (HipFrame.Of(n, h, c, z0, ze) is not { } f) return null;
        var (w, o, t, tanD, zr, zf) = (n.Width, n.Overhang, n.Thickness, f.TanD, f.Zr, f.Zf);
        var (left, right, hipPl, slope, top, deep) = (f.Top[0], f.Top[1], f.Top[2], f.Slope, f.Top, f.Deep);
        double Z((double A, double B, double C) p, double u, double s) => HipFrame.Z(p, u, s);
        Vec3 P(double u, double s, double z) => f.P(u, s, z);
        List<(double U, double S)> Region(int i, double u0, double u1, double s0) => f.Region(i, u0, u1, s0, slope, top[i]);
        var planes = new List<Vec3[]>();
        for (var i = 0; i < top.Length; i++)
        {
            var r = Region(i, -w / 2 - o, w / 2 + o, -o);
            if (r.Count > 2) planes.Add([.. r.Select(q => P(q.U, q.S, Z(top[i], q.U, q.S)))]);
        }
        // The notch: under the walls, wherever the dormer's roof stands over the slope (each plane over it: convex).
        List<(double U, double S)> nq = [(-w / 2, 0), (w / 2, 0), (w / 2, deep), (-w / 2, deep)];
        foreach (var p in top) nq = nq.Count > 2 ? Clip(nq, (slope.A - p.A, slope.B - p.B, slope.C - p.C)) : nq;
        // And where its roof's top stands over the top of the roof it is in: that roof's covering laps over it beyond.
        if (band is { } bd)
        {
            var mainTop = f.Lift(slope, bd.MainDepth);
            foreach (var p in top) nq = nq.Count > 2 ? Clip(nq, (mainTop.A - f.Lift(p, bd.Depth).A, mainTop.B - p.B, mainTop.C - p.C)) : nq;
        }
        if (nq.Count < 3) return null;
        var notch = nq.Select(q => P(q.U, q.S, Z(slope, q.U, q.S))).ToArray();
        // The front wall: from the slope up to the roof's lowest plane along s = 0, its corners where two planes cross.
        double Roof(double u, double s) => top.Min(p => Z(p, u, s));
        var us = new List<double> { -w / 2, w / 2, 0 };
        foreach (var (p, q) in new[] { (left, hipPl), (right, hipPl) })
            if (Math.Abs(p.B - q.B) > 1e-12) { var u = (q.A - p.A) / (p.B - q.B); if (u > -w / 2 && u < w / 2) us.Add(u); }
        us = [.. us.Distinct().OrderByDescending(u => u)];
        var front = new List<Vec3> { P(-w / 2, 0, z0), P(w / 2, 0, z0) };
        // The top's corners, less those on a straight run (the ridge's middle under a hip).
        var tops = us.Select(u => (U: u, Z: Roof(u, 0))).ToList();
        for (var i = tops.Count - 2; i > 0; i--)
        {
            var (a, b, q) = (tops[i - 1], tops[i], tops[i + 1]);
            if (Math.Abs((b.U - a.U) * (q.Z - a.Z) - (b.Z - a.Z) * (q.U - a.U)) < 1e-9) tops.RemoveAt(i);
        }
        front.AddRange(tops.Select(q => P(q.U, 0, q.Z)));
        var se = (ze - z0) / h.Tan;
        Vec3[] cheekL = [P(-w / 2, 0, z0), P(-w / 2, se, ze), P(-w / 2, 0, ze)];
        Vec3[] cheekR = [P(w / 2, 0, z0), P(w / 2, 0, ze), P(w / 2, se, ze)];
        // The front window: centred, from 0.15 m over the slope; at most 0.15 m under the hip's foot and 0.25 m in from the rakes
        // at its top, its width and height as asked within that.
        var wb = z0 + 0.15;
        var wt = n.WindowHeight is { } wh ? Math.Min(wb + wh, zf - 0.15) : zf - 0.15;
        var ww = Math.Min(2 * (Math.Min(w / 2, (zr - wt) / tanD) - 0.25), n.WindowWidth ?? double.MaxValue);
        Vec3[]? win = ww > 0.3 && wt - wb > 0.3 ? [P(-ww / 2, 0, wb), P(ww / 2, 0, wb), P(ww / 2, 0, wt), P(-ww / 2, 0, wt)] : null;
        return new DormerParts(notch, planes, [.. front], cheekL, cheekR, win, t);
    }

    /// <summary>
    /// A half-hip dormer's planes over (u along the eave, s up the slope from the front wall), each z = A + B·u + C·s: its two
    /// sides and its hip (<see cref="Top"/>), the slope it stands on, and the plan point (u, s) at height z.
    /// </summary>
    sealed record HipFrame((double A, double B, double C)[] Top, (double A, double B, double C) Slope, double TanD, double Zr, double Zf, double Deep, Vec2 C, Host H)
    {
        public static HipFrame? Of(RoofOpening n, Host h, Vec2 c, double z0, double ze)
        {
            var w = n.Width;
            var tanD = Math.Tan(n.Pitch * Math.PI / 180);
            var zr = ze + w / 2 * tanD;
            var hip = Math.Clamp(n.HipHeight ?? (zr - ze) / 3, 0, zr - ze);
            if (hip < 1e-3) return null;
            var zf = zr - hip;
            var tanH = Math.Tan(Math.Clamp(n.HipPitch ?? n.Pitch, 1, 85) * Math.PI / 180);
            // Deep enough that the ridge has met the slope.
            return new HipFrame([(zr, tanD, 0), (zr, -tanD, 0), (zf, 0, tanH)], (z0, 0, h.Tan), tanD, zr, zf, (zr - z0) / h.Tan + 1, c, h);
        }

        public static double Z((double A, double B, double C) p, double u, double s) => p.A + p.B * u + p.C * s;

        /// <summary>The plane lifted by a thickness square to it.</summary>
        public (double A, double B, double C) Lift((double A, double B, double C) p, double d) => (p.A + d * Math.Sqrt(1 + p.B * p.B + p.C * p.C), p.B, p.C);

        public Vec3 P(double u, double s, double z) { var q = C + H.D * u + H.N * s; return q.At(z); }

        /// <summary>The plane's upward normal in the world.</summary>
        public Vec3 Normal((double A, double B, double C) p) { var g = H.D * p.B + H.N * p.C; return new Vec3(-g.X, -g.Y, 1); }

        /// <summary>
        /// Where plane i is the roof (the lowest of the three, under its own <paramref name="own"/>, a lifted copy or itself) and
        /// <paramref name="own"/> stands over <paramref name="floor"/>, inside the box given; convex, counter-clockwise.
        /// </summary>
        public List<(double U, double S)> Region(int i, double u0, double u1, double s0, (double A, double B, double C) floor, (double A, double B, double C) own, double deep = 0)
        {
            var d = Math.Max(Deep, deep);
            List<(double U, double S)> poly = [(u0, s0), (u1, s0), (u1, d), (u0, d)];
            for (var j = 0; j < Top.Length && poly.Count > 2; j++)
                if (j != i) poly = Clip(poly, (Top[i].A - Top[j].A, Top[i].B - Top[j].B, Top[i].C - Top[j].C));
            return poly.Count > 2 ? Clip(poly, (floor.A - own.A, floor.B - own.B, floor.C - own.C)) : poly;
        }
    }

    /// <summary>
    /// A half-hip dormer's roof as bodies <paramref name="depth"/> thick square to their planes: each cut by the others' tops (no
    /// horns where a steep side meets the flatter hip), carried back until its top meets the top of the roof it stands on
    /// (<paramref name="mainDepth"/> thick), so that roof's cut edge never stands over it, and kept above that roof's underside.
    /// </summary>
    static List<Solid> HalfHipRoof(Placed p, double depth, double mainDepth)
    {
        var (n, h, c) = (p.Opening, p.Host, p.Center);
        var z0 = h.Z(c);
        if (HipFrame.Of(n, h, c, z0, z0 + n.WallHeight) is not { } f) return [];
        var (w, o) = (n.Width, n.Overhang);
        double Vertical((double A, double B, double C) q, double d) => d * Math.Sqrt(1 + q.B * q.B + q.C * q.C);
        var lifted = f.Top.Select(q => f.Lift(q, depth)).ToArray();
        var mainTop = f.Lift(f.Slope, mainDepth);
        var deep = (lifted.Max(q => q.A) - mainTop.A) / f.Slope.C + 1;
        var o2 = new List<Solid>();
        for (var i = 0; i < f.Top.Length; i++)
        {
            var r = f.Region(i, -w / 2 - o, w / 2 + o, -o, mainTop, lifted[i], deep);
            if (r.Count < 3) continue;
            var profile = r.Select(q => f.P(q.U, q.S, HipFrame.Z(f.Top[i], q.U, q.S))).ToArray();
            var keep = new List<(Vec3 Point, Vec3 Normal)> { (f.P(0, 0, f.Slope.A), f.Normal(f.Slope)) };
            for (var j = 0; j < f.Top.Length; j++)
                if (j != i) keep.Add((f.P(0, 0, lifted[j].A), -f.Normal(lifted[j])));
            if (Prism.ExtrudeClipped(profile, new Vec3(0, 0, Vertical(f.Top[i], depth)), keep, "dormer-roof") is { } s) o2.Add(s);
        }
        return o2;
    }

    /// <summary>A convex polygon kept where a + b·u + c·s ≤ 0 (Sutherland–Hodgman, one edge).</summary>
    static List<(double U, double S)> Clip(List<(double U, double S)> poly, (double A, double B, double C) f)
    {
        double F((double U, double S) p) => f.A + f.B * p.U + f.C * p.S;
        var outList = new List<(double U, double S)>();
        for (var i = 0; i < poly.Count; i++)
        {
            var (p, q) = (poly[i], poly[(i + 1) % poly.Count]);
            var (fp, fq) = (F(p), F(q));
            if (fp <= 1e-12) outList.Add(p);
            if ((fp < -1e-12 && fq > 1e-12) || (fp > 1e-12 && fq < -1e-12))
            {
                var k = fp / (fp - fq);
                outList.Add((p.U + (q.U - p.U) * k, p.S + (q.S - p.S) * k));
            }
        }
        // Points closer than a tenth of a millimetre are one.
        var clean = new List<(double U, double S)>();
        foreach (var p in outList)
            if (clean.Count == 0 || Math.Abs(p.U - clean[^1].U) + Math.Abs(p.S - clean[^1].S) > 1e-7) clean.Add(p);
        if (clean.Count > 1 && Math.Abs(clean[0].U - clean[^1].U) + Math.Abs(clean[0].S - clean[^1].S) <= 1e-7) clean.RemoveAt(clean.Count - 1);
        return clean;
    }

    /// <summary>A dormer: its walls (the front with its window), its roof, its pane.</summary>
    public static (List<Solid> Walls, List<Solid> Roof, List<Solid> Glass, PlanItem Plan) DormerGeometry(Placed p, double coveringThickness, double mainDepth = 0)
    {
        var d = DormerShape(p.Opening, p.Host, p.Center)!;
        var walls = new List<Solid>();
        var roof = new List<Solid>();
        var glass = new List<Solid>();
        var back = new Vec3(p.Host.N.X, p.Host.N.Y, 0) * d.Thickness;
        var side = new Vec3(p.Host.D.X, p.Host.D.Y, 0) * d.Thickness;
        if (Prism.Extrude(d.Front, d.FrontWindow is { } fw ? [fw] : null, back, "dormer") is { } front) walls.Add(front);
        if (Prism.Extrude(d.CheekL, null, side, "dormer") is { } l) walls.Add(l);
        if (Prism.Extrude(d.CheekR, null, -side, "dormer") is { } r) walls.Add(r);
        if (p.Opening.DormerShape == RoofOpening.HalfHipShape && HalfHipRoof(p, coveringThickness + DormerRoofDepth, mainDepth) is { Count: > 0 } hipRoof)
            roof.AddRange(hipRoof);
        else foreach (var pl in d.RoofPlanes)
        {
            var cos = Math.Abs(VecMath.NewellNormal(pl).Normalized().Z);
            if (Prism.Extrude(pl, null, new Vec3(0, 0, (coveringThickness + 0.12) / cos), "dormer-roof") is { } s) roof.Add(s);
        }
        if (d.FrontWindow is { } win && Prism.Extrude(win.Select(q => q + back * 0.4).ToArray(), null, back * 0.2, "glass") is { } g) glass.Add(g);
        return (walls, roof, glass, new PlanItem("overhead", true, p.Hole.Select(q => q.Xy).ToArray()));
    }

    /// <summary>What the openings count and cover: roof windows by size; dormers' walls (less their windows) and their covering.</summary>
    public static IEnumerable<Quantity> Quantities(IReadOnlyList<Placed> placed)
    {
        var windows = placed.Where(p => p.Opening.Kind == RoofOpening.Window).ToList();
        var dormers = placed.Where(p => p.Opening.Kind == RoofOpening.Dormer).ToList();
        if (windows.Count > 0) yield return new Quantity("RoofWindows", windows.Count, "COUNT", "Roof windows");
        foreach (var q in RoofCutouts.Quantities(placed)) yield return q;
        if (dormers.Count == 0) yield break;
        yield return new Quantity("Dormers", dormers.Count, "COUNT", "Dormers");
        var parts = dormers.Select(p => DormerShape(p.Opening, p.Host, p.Center)!).ToList();
        yield return new Quantity("DormerWallArea", parts.Sum(d => Area(d.Front) - (d.FrontWindow is { } fw ? Area(fw) : 0) + Area(d.CheekL) + Area(d.CheekR)), "AREA", "Dormer walls (front and cheeks)");
        yield return new Quantity("DormerRoofArea", parts.Sum(d => d.RoofPlanes.Sum(Area)), "AREA", "Dormer covering");
    }

    /// <summary>The dormers' covering, sloped (decision 335): the area of each dormer's roof planes; none without dormers.</summary>
    public static (int Count, double Area) DormerRoofs(IReadOnlyList<Placed> placed)
    {
        var dormers = placed.Where(p => p.Opening.Kind == RoofOpening.Dormer).Select(p => DormerShape(p.Opening, p.Host, p.Center)).OfType<DormerParts>().ToList();
        return (dormers.Count, dormers.Sum(d => d.RoofPlanes.Sum(Area)));
    }
}

/// <summary>
/// Each roof window's and dormer's frame on its slope, told to the interface with the roof (<c>openingFrames</c>, by the
/// opening's id; never stored): the eave's direction <c>d</c> and the up-slope one <c>n</c> in plan, and <c>k</c>, what a
/// length up the slope measures in plan. The roof's grips stand on a window's edges and corners and a dormer's sides by it,
/// and dragging one resizes it on the slope (decision 280).
/// </summary>
public sealed class RoofOpeningFrames : INodeProps
{
    public void Add(Entity e, IModelView m, JsonObject props)
    {
        if (e.Class != IfcClass.Roof || e.Attrs["openings"] is not JsonArray { Count: > 0 }) return;
        if (RoofTop.ShapeOf(e, m) is not { } s) return;
        var frames = new JsonObject();
        // A cut-out's front line's middle (decision 1155): on the eave when it opens onto it, so its grips stand on it.
        var cutouts = RoofOpenings.Of(e).Any(o => o.Kind == RoofOpening.Cutout)
            ? RoofOpenings.Place(e, s, m, []).Where(p => p.Cutout != null).ToDictionary(p => p.Opening.Id, p => p.Cutout!.C) : [];
        foreach (var o in RoofOpenings.Of(e))
            if (RoofOpenings.HostAt(s, o.At) is { } h)
            {
                var f = new JsonObject
                {
                    ["d"] = new JsonArray(h.D.X, h.D.Y),
                    ["n"] = new JsonArray(h.N.X, h.N.Y),
                    ["k"] = Math.Cos(Math.Atan(h.Tan)),
                };
                if (cutouts.TryGetValue(o.Id, out var c)) f["c"] = new JsonArray(Math.Round(c.X, 6), Math.Round(c.Y, 6));
                frames[o.Id] = f;
            }
        if (frames.Count > 0) props["openingFrames"] = frames;
    }
}
