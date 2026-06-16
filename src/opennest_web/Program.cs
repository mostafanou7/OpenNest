using System.Diagnostics;
using System.Globalization;
using Microsoft.AspNetCore.Http.Features;
using NestPhysics;
using NfpNest;
using OpenNestConsole;

var builder = WebApplication.CreateBuilder(args);
builder.Services.Configure<FormOptions>(options =>
{
    options.MultipartBodyLengthLimit = 20 * 1024 * 1024;
});

var app = builder.Build();

app.UseDefaultFiles();
app.UseStaticFiles();

app.MapGet("/api/health", () => Results.Ok(new
{
    ok = true,
    engines = new[]
    {
        new EngineHealth("collision", NativeSolverHealth.Exists("nest_physics")),
        new EngineHealth("nfp", NativeSolverHealth.Exists("nfp_nest"))
    },
    svgInput = "polyline"
}));

app.MapPost("/api/nest", async (HttpRequest request) =>
{
    if (!request.HasFormContentType)
        return Results.BadRequest(new NestError("Expected multipart/form-data."));

    var form = await request.ReadFormAsync();
    var file = form.Files.GetFile("file");
    if (file is null || file.Length == 0)
        return Results.BadRequest(new NestError("Upload an SVG file."));

    if (file.Length > 20 * 1024 * 1024)
        return Results.BadRequest(new NestError("SVG is too large. Limit is 20 MB."));

    string svgText;
    using (var reader = new StreamReader(file.OpenReadStream()))
        svgText = await reader.ReadToEndAsync();

    var rings = SvgPolylineReader.ReadRingsFromText(svgText);
    bool skipFirst = ReadBool(form, "skipFirst", true);
    if (skipFirst && rings.Count > 1)
        rings.RemoveAt(0);

    if (rings.Count == 0)
    {
        return Results.BadRequest(new NestError(
            "No polyline rings were found. This first web version supports SVG <polyline points=\"x,y ...\"> input."));
    }

    var options = new NestOptions(
        Engine: ReadString(form, "engine", "collision"),
        SheetWidth: ReadDouble(form, "sheetWidth", 510),
        SheetHeight: ReadDouble(form, "sheetHeight", 635),
        Budget: ReadInt(form, "budget", 2000),
        Rotations: ReadInt(form, "rotations", 4),
        MaxSheets: ReadInt(form, "maxSheets", 6),
        Spacing: ReadDouble(form, "spacing", 0),
        Seed: ReadInt(form, "seed", 100),
        TimeBudgetSecs: ReadDouble(form, "timeBudgetSecs", 0),
        CollisionStarts: ReadInt(form, "collisionStarts", 1),
        CollisionPoleMax: ReadInt(form, "collisionPoleMax", 0),
        CollisionCompact: ReadInt(form, "collisionCompact", 1),
        CollisionFitMode: ReadInt(form, "collisionFitMode", 0),
        NfpPlacementType: ReadInt(form, "nfpPlacementType", 1),
        NfpMutationRate: ReadInt(form, "nfpMutationRate", 10),
        NfpPopulationSize: ReadInt(form, "nfpPopulationSize", 10),
        NfpGenerations: ReadInt(form, "nfpGenerations", Math.Max(1, ReadInt(form, "budget", 2000) / 200)),
        NfpMode: ReadInt(form, "nfpMode", 1),
        NfpUseParallel: ReadBool(form, "nfpUseParallel", true),
        NfpTryAllRotations: ReadBool(form, "nfpTryAllRotations", false),
        NfpExactNfp: ReadBool(form, "nfpExactNfp", false),
        NfpEdgeSamples: ReadInt(form, "nfpEdgeSamples", -1),
        NfpCompactionPasses: ReadInt(form, "nfpCompactionPasses", 0),
        NfpCurveTolerance: ReadDouble(form, "nfpCurveTolerance", 0.72));

    try
    {
        var result = await NestWebRunner.RunAsync(rings, options, request.HttpContext.RequestAborted);
        return Results.Ok(result);
    }
    catch (DllNotFoundException ex)
    {
        return Results.Problem(
            title: "Native solver DLL not found",
            detail: ex.Message,
            statusCode: StatusCodes.Status500InternalServerError);
    }
    catch (BadImageFormatException ex)
    {
        return Results.Problem(
            title: "Native solver architecture mismatch",
            detail: ex.Message,
            statusCode: StatusCodes.Status500InternalServerError);
    }
    catch (ArgumentException ex)
    {
        return Results.BadRequest(new NestError(ex.Message));
    }
});

app.Run();

static string ReadString(IFormCollection form, string key, string fallback)
{
    return form.TryGetValue(key, out var value) && !string.IsNullOrWhiteSpace(value)
        ? value.ToString()
        : fallback;
}

static bool ReadBool(IFormCollection form, string key, bool fallback)
{
    if (!form.TryGetValue(key, out var value)) return fallback;
    return bool.TryParse(value.ToString(), out bool parsed) ? parsed : fallback;
}

static int ReadInt(IFormCollection form, string key, int fallback)
{
    if (!form.TryGetValue(key, out var value)) return fallback;
    return int.TryParse(value.ToString(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int parsed)
        ? parsed
        : fallback;
}

static double ReadDouble(IFormCollection form, string key, double fallback)
{
    if (!form.TryGetValue(key, out var value)) return fallback;
    return double.TryParse(value.ToString(), NumberStyles.Float, CultureInfo.InvariantCulture, out double parsed)
        ? parsed
        : fallback;
}

internal sealed record NestOptions(
    string Engine,
    double SheetWidth,
    double SheetHeight,
    int Budget,
    int Rotations,
    int MaxSheets,
    double Spacing,
    int Seed,
    double TimeBudgetSecs,
    int CollisionStarts,
    int CollisionPoleMax,
    int CollisionCompact,
    int CollisionFitMode,
    int NfpPlacementType,
    int NfpMutationRate,
    int NfpPopulationSize,
    int NfpGenerations,
    int NfpMode,
    bool NfpUseParallel,
    bool NfpTryAllRotations,
    bool NfpExactNfp,
    int NfpEdgeSamples,
    int NfpCompactionPasses,
    double NfpCurveTolerance);

internal sealed record NestError(string Error);

internal sealed record EngineHealth(string Name, bool Available);

internal static class NativeSolverHealth
{
    public static bool Exists(string libraryName)
    {
        string extension = OperatingSystem.IsWindows()
            ? ".dll"
            : OperatingSystem.IsMacOS()
                ? ".dylib"
                : ".so";

        return File.Exists(Path.Combine(AppContext.BaseDirectory, libraryName + extension));
    }
}

internal sealed record NestResult(
    string Engine,
    int PartCount,
    int PlacedCount,
    int SheetCount,
    double SheetWidth,
    double SheetHeight,
    double PartArea,
    double SheetArea,
    double Utilization,
    double ElapsedMs,
    string Svg,
    IReadOnlyList<PlacementDto> Placements);

internal sealed record PlacementDto(
    int PartIndex,
    int SheetId,
    double[] Xy);

internal static class NestWebRunner
{
    private static readonly SemaphoreSlim CollisionGate = new(1, 1);
    private static readonly SemaphoreSlim NfpGate = new(1, 1);

    public static async Task<NestResult> RunAsync(List<double[]> parts, NestOptions options, CancellationToken cancellationToken)
    {
        Validate(parts, options);
        string engine = options.Engine.Trim().ToLowerInvariant();

        return engine switch
        {
            "collision" or "physics" => await RunLockedAsync(CollisionGate, () => RunCollision(parts, options), cancellationToken),
            "nfp" or "opennest2" => await RunLockedAsync(NfpGate, () => RunNfp(parts, options), cancellationToken),
            _ => throw new ArgumentException("Engine must be 'collision' or 'nfp'.")
        };
    }

    private static async Task<NestResult> RunLockedAsync(SemaphoreSlim gate, Func<NestResult> run, CancellationToken cancellationToken)
    {
        await gate.WaitAsync(cancellationToken);
        try
        {
            return await Task.Run(run, cancellationToken);
        }
        finally
        {
            gate.Release();
        }
    }

    private static NestResult RunCollision(List<double[]> parts, NestOptions options)
    {
        var sw = Stopwatch.StartNew();
        int n = parts.Count;
        NestFlatten.Concat(parts, out int[] pvc, out double[] pxy);

        var sheetRing = RectRing(options.SheetWidth, options.SheetHeight);
        NestFlatten.Concat(new List<double[]> { sheetRing }, out int[] sovc, out double[] soxy);

        int[] shc = new int[1];
        int[] hvc = new int[1];
        double[] hxy = new double[1];
        int[] phc = new int[n];
        int[] phvc = new int[1];
        double[] phxy = new double[1];

        var np = new NpParams
        {
            num_rotations = options.Rotations,
            spacing = options.Spacing,
            simplify_tolerance = 0.0,
            seed = options.Seed,
            time_budget_secs = options.TimeBudgetSecs,
            iter_budget = options.Budget,
            iter_mode = 1,
            max_sheets = options.MaxSheets,
            n_starts = options.CollisionStarts,
            part_holes_mode = 0,
            pole_max = options.CollisionPoleMax,
            final_compact = options.CollisionCompact,
            fit_mode = options.CollisionFitMode
        };

        var tx = new double[n];
        var ty = new double[n];
        var ang = new double[n];
        var sid = new int[n];

        NestPhysicsWrapper.np_cancel_reset();
        int rc = NestPhysicsWrapper.np_nest(
            n, pvc, pxy, null, 1, sovc, soxy, shc, hvc, hxy,
            phc, phvc, phxy, ref np, tx, ty, ang, sid, out int nSheets);

        if (rc != 0)
            throw new ArgumentException($"np_nest returned error code {rc}.");

        var placements = new List<NestFlatten.Placement>(n);
        int placed = 0;
        for (int i = 0; i < n; i++)
        {
            if (sid[i] >= 0) placed++;
            placements.Add(new NestFlatten.Placement
            {
                PartIndex = i,
                SheetId = sid[i],
                Xy = NestFlatten.PlaceRing(parts[i], ang[i], tx[i], ty[i])
            });
        }

        sw.Stop();
        return BuildResult("collision", parts, placements, placed, Math.Max(nSheets, 1), options, sw.Elapsed.TotalMilliseconds);
    }

    private static NestResult RunNfp(List<double[]> parts, NestOptions options)
    {
        var sw = Stopwatch.StartNew();
        int n = parts.Count;
        NestFlatten.Concat(parts, out int[] pvc, out double[] pxy);

        int[] pqty = new int[n];
        Array.Fill(pqty, 1);
        int[] phc = new int[n];
        int[] phvc = new int[1];
        double[] phxy = new double[1];

        var sheetList = new List<double[]>();
        for (int s = 0; s < options.MaxSheets; s++)
            sheetList.Add(RectRing(options.SheetWidth, options.SheetHeight));

        NestFlatten.Concat(sheetList, out int[] svc, out double[] sxy);
        int[] shc = new int[sheetList.Count];
        int[] shvc = new int[1];
        double[] shxy = new double[1];

        var pr = new NfpParams
        {
            placementType = options.NfpPlacementType,
            rotations = options.Rotations,
            mutationRate = options.NfpMutationRate,
            populationSize = options.NfpPopulationSize,
            seed = options.Seed,
            curveTolerance = options.NfpCurveTolerance,
            clipperScale = 1e7,
            spacing = Math.Max(options.Spacing, 0),
            sheetSpacing = 0,
            rotationLimit = 360,
            useHoles = 0,
            exploreConcave = 0,
            clipByHull = 0,
            clipByRects = 1,
            simplify = 0,
            mode = options.NfpMode,
            generations = options.NfpGenerations,
            numSeeds = 0,
            useParallel = options.NfpUseParallel ? 1 : 0,
            timeBudgetSecs = options.TimeBudgetSecs,
            maxSheets = 0,
            edgeSamples = options.NfpEdgeSamples,
            compactionPasses = options.NfpCompactionPasses,
            tryAllRotations = options.NfpTryAllRotations ? 1 : 0,
            exactNfp = options.NfpExactNfp ? 1 : 0
        };

        var tx = new double[n];
        var ty = new double[n];
        var ang = new double[n];
        var sid = new int[n];
        var pidx = new int[n];

        NfpNestWrapper.nfp_cancel_reset();
        int placedCount = NfpNestWrapper.nfp_nest(
            n, pvc, pxy, pqty, null, phc, phvc, phxy,
            sheetList.Count, svc, sxy, shc, shvc, shxy,
            ref pr, tx, ty, ang, sid, pidx, out int nSheets, out _);

        if (placedCount < 0)
            throw new ArgumentException($"nfp_nest returned error code {placedCount}.");

        var placements = new List<NestFlatten.Placement>(n);
        int placed = 0;
        for (int k = 0; k < n; k++)
        {
            int src = pidx[k] >= 0 && pidx[k] < n ? pidx[k] : k;
            if (sid[k] >= 0) placed++;
            double angleRad = ang[k] * Math.PI / 180.0;
            placements.Add(new NestFlatten.Placement
            {
                PartIndex = src,
                SheetId = sid[k],
                Xy = NestFlatten.PlaceRing(parts[src], angleRad, tx[k], ty[k])
            });
        }

        sw.Stop();
        return BuildResult("nfp", parts, placements, placed, Math.Max(nSheets, 1), options, sw.Elapsed.TotalMilliseconds);
    }

    private static NestResult BuildResult(
        string engine,
        List<double[]> parts,
        List<NestFlatten.Placement> placements,
        int placed,
        int nSheets,
        NestOptions options,
        double elapsedMs)
    {
        string svg = SvgWriter.ToSvg(placements, options.SheetWidth, options.SheetHeight, nSheets);
        double partArea = parts.Sum(p => Math.Abs(SignedArea(p)));
        double sheetArea = options.SheetWidth * options.SheetHeight * Math.Max(nSheets, 1);
        double utilization = sheetArea > 0 ? partArea / sheetArea : 0;

        return new NestResult(
            engine,
            parts.Count,
            placed,
            nSheets,
            options.SheetWidth,
            options.SheetHeight,
            partArea,
            sheetArea,
            utilization,
            elapsedMs,
            svg,
            placements.Select(p => new PlacementDto(p.PartIndex, p.SheetId, p.Xy)).ToList());
    }

    private static void Validate(List<double[]> parts, NestOptions options)
    {
        if (parts.Count == 0) throw new ArgumentException("No parts were provided.");
        if (options.SheetWidth <= 0 || options.SheetHeight <= 0) throw new ArgumentException("Sheet dimensions must be positive.");
        if (options.Budget <= 0) throw new ArgumentException("Budget must be positive.");
        if (options.Rotations < 1 || options.Rotations > 360) throw new ArgumentException("Rotations must be between 1 and 360.");
        if (options.MaxSheets < 1 || options.MaxSheets > 100) throw new ArgumentException("Max sheets must be between 1 and 100.");
        if (options.TimeBudgetSecs < 0) throw new ArgumentException("Time budget cannot be negative.");
        if (options.CollisionStarts < 1 || options.CollisionStarts > 64) throw new ArgumentException("Collision starts must be between 1 and 64.");
        if (options.CollisionPoleMax < 0 || options.CollisionPoleMax > 64) throw new ArgumentException("Collision poles must be between 0 and 64.");
        if (options.CollisionCompact < 0 || options.CollisionCompact > 2) throw new ArgumentException("Collision compact must be 0, 1, or 2.");
        if (options.CollisionFitMode < 0 || options.CollisionFitMode > 1) throw new ArgumentException("Collision fit mode must be 0 or 1.");
        if (options.NfpPlacementType < 0 || options.NfpPlacementType > 2) throw new ArgumentException("NFP placement type must be 0, 1, or 2.");
        if (options.NfpMutationRate < 0 || options.NfpMutationRate > 100) throw new ArgumentException("NFP mutation rate must be between 0 and 100.");
        if (options.NfpPopulationSize < 1 || options.NfpPopulationSize > 100000) throw new ArgumentException("NFP population size must be positive.");
        if (options.NfpGenerations < 1) throw new ArgumentException("NFP generations must be positive.");
        if (options.NfpMode < 0 || options.NfpMode > 2) throw new ArgumentException("NFP mode must be 0, 1, or 2.");
        if (options.NfpEdgeSamples < -1) throw new ArgumentException("NFP edge samples must be -1 or greater.");
        if (options.NfpCompactionPasses < -1) throw new ArgumentException("NFP compaction passes must be -1 or greater.");
        if (options.NfpCurveTolerance <= 0) throw new ArgumentException("NFP curve tolerance must be positive.");
        if (parts.Any(p => p.Length < 6 || p.Length % 2 != 0)) throw new ArgumentException("Every part must contain at least three XY vertices.");
    }

    private static double[] RectRing(double w, double h) => new[] { 0, 0, w, 0, w, h, 0, h };

    private static double SignedArea(double[] ring)
    {
        double a = 0;
        int nv = ring.Length / 2;
        for (int i = 0; i < nv; i++)
        {
            int j = (i + 1) % nv;
            a += ring[2 * i] * ring[2 * j + 1] - ring[2 * j] * ring[2 * i + 1];
        }
        return a * 0.5;
    }
}
