using KtdCam.Core.Geometry;
using KtdCam.Core.Model;
using KtdCam.Core.Toolpaths;

namespace KtdCam.Viewport;

public enum EntityKind { Geometry, Outline, Circle, Cut, Rapid, Stock }

public readonly record struct Seg(double X1, double Y1, double X2, double Y2, int Entity)
{
    public double Length => Math.Sqrt((X2 - X1) * (X2 - X1) + (Y2 - Y1) * (Y2 - Y1));
}

public sealed record SceneEntity(string Id, string Layer, EntityKind Kind, int First, int Count)
{
    public bool Selectable => Kind is EntityKind.Geometry or EntityKind.Outline or EntityKind.Circle;
}

/// <summary>Cảnh 2D phẳng hóa: mọi cung đã rời rạc thành đoạn thẳng, nhóm theo thực thể (contour / lỗ / đường dao).</summary>
public sealed class Scene
{
    public IReadOnlyList<Seg> Segs { get; }
    public IReadOnlyList<SceneEntity> Entities { get; }
    public Point2D Min { get; }
    public Point2D Max { get; }
    public int Version { get; }
    private static int _ver;

    internal Scene(Seg[] segs, List<SceneEntity> ents)
    {
        Segs = segs; Entities = ents; Version = Interlocked.Increment(ref _ver);
        double x0 = double.MaxValue, y0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue;
        foreach (var s in segs)
        {
            x0 = Math.Min(x0, Math.Min(s.X1, s.X2)); x1 = Math.Max(x1, Math.Max(s.X1, s.X2));
            y0 = Math.Min(y0, Math.Min(s.Y1, s.Y2)); y1 = Math.Max(y1, Math.Max(s.Y1, s.Y2));
        }
        if (segs.Length == 0) { x0 = y0 = 0; x1 = y1 = 100; }
        Min = new(x0, y0); Max = new(x1, y1);
    }
}

public static class SceneBuilder
{
    public static Scene Build(CamJob job, IReadOnlyList<Toolpath>? paths = null, double chordTol = 0.01) =>
        Build(job.Geometry, job.Circles, paths ?? Array.Empty<Toolpath>(), job.Frame, job.Input.StockMarginXY, chordTol);

    public static Scene Build(IEnumerable<Contour> contours, IEnumerable<CircleFeature> circles, IEnumerable<Toolpath> paths,
        PartFrame? frame = null, double stockMargin = 0, double chordTol = 0.01)
    {
        var segs = new List<Seg>();
        var ents = new List<SceneEntity>();

        void Poly(IReadOnlyList<Point2D> pts, int ent)
        {
            for (int i = 1; i < pts.Count; i++)
                if (pts[i - 1] != pts[i]) segs.Add(new Seg(pts[i - 1].X, pts[i - 1].Y, pts[i].X, pts[i].Y, ent));
        }

        if (frame != null && frame.Max.X > frame.Min.X)
        {
            int e = ents.Count; int f = segs.Count;
            double x0 = frame.Min.X - stockMargin, y0 = frame.Min.Y - stockMargin, x1 = frame.Max.X + stockMargin, y1 = frame.Max.Y + stockMargin;
            Poly(new Point2D[] { new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1), new(x0, y0) }, e);
            ents.Add(new SceneEntity("STOCK", "STOCK", EntityKind.Stock, f, segs.Count - f));
        }
        foreach (var c in contours)
        {
            int e = ents.Count; int f = segs.Count;
            Poly(ContourOps.Flatten(c, chordTol), e);
            ents.Add(new SceneEntity(c.Id, c.Layer, c.Layer == "91" ? EntityKind.Outline : EntityKind.Geometry, f, segs.Count - f));
        }
        foreach (var c in circles)
        {
            int e = ents.Count; int f = segs.Count;
            var ring = new Contour(c.Id, new[]
            {
                SegmentOps.Arc(new(c.Center.X + c.Radius, c.Center.Y), new(c.Center.X - c.Radius, c.Center.Y), c.Center, true),
                SegmentOps.Arc(new(c.Center.X - c.Radius, c.Center.Y), new(c.Center.X + c.Radius, c.Center.Y), c.Center, true),
            }, true, c.Layer);
            Poly(ContourOps.Flatten(ring, chordTol), e);
            ents.Add(new SceneEntity(c.Id, c.Layer, EntityKind.Circle, f, segs.Count - f));
        }
        foreach (var p in paths) AddToolpath(p, segs, ents, chordTol);
        return new Scene(segs.ToArray(), ents);
    }

    private static void AddToolpath(Toolpath p, List<Seg> segs, List<SceneEntity> ents, double tol)
    {
        int eCut = ents.Count, eRap = eCut + 1;
        var cut = new List<Seg>(); var rap = new List<Seg>();
        var cur = new Point2D(p.Start.X, p.Start.Y);
        foreach (var it in p.Items)
        {
            if (it is Move m)
            {
                var to = new Point2D(m.End.X, m.End.Y);
                if (m.Type == MoveType.Rapid) { if (cur != to) rap.Add(new Seg(cur.X, cur.Y, to.X, to.Y, eRap)); }
                else if (m.Type == MoveType.Linear) { if (cur != to) cut.Add(new Seg(cur.X, cur.Y, to.X, to.Y, eCut)); }
                else if (m.Center != null)
                {
                    var arc = SegmentOps.Arc(cur, to, m.Center.Value, m.Type == MoveType.ArcCCW);
                    var pts = ContourOps.Flatten(new Contour("a", new[] { arc }, false, ""), tol);
                    for (int i = 1; i < pts.Count; i++) cut.Add(new Seg(pts[i - 1].X, pts[i - 1].Y, pts[i].X, pts[i].Y, eCut));
                }
                cur = to;
            }
            else if (it is DrillCycle dc)
            {
                foreach (var h in dc.Holes)
                {
                    cut.Add(new Seg(h.X - 0.6, h.Y, h.X + 0.6, h.Y, eCut)); cut.Add(new Seg(h.X, h.Y - 0.6, h.X, h.Y + 0.6, eCut));
                    cur = h;
                }
            }
        }
        int f = segs.Count; segs.AddRange(cut);
        ents.Add(new SceneEntity(p.OperationId, p.OperationId, EntityKind.Cut, f, cut.Count));
        f = segs.Count; segs.AddRange(rap);
        ents.Add(new SceneEntity(p.OperationId, p.OperationId, EntityKind.Rapid, f, rap.Count));
    }
}
