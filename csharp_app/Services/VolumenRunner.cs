using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace KontaktVolumen.Services;

/// <summary>
/// Subprocess wrapper around the Python `volumen` pipeline. The C# demo
/// app never re-implements point-cloud math; it shells out to `uv run
/// python volumen.py ...` (or a dedicated tmp/*.py helper) and displays
/// the PNG / stdout output.
///
/// Resolves the volumen repo root at construction time relative to the
/// executing assembly so the app works from any build output location.
/// </summary>
public class VolumenRunner
{
    public string VolumenRoot { get; }
    public string? ScansFolder { get; set; }
    public string ConfigPath { get; set; } = "configs/run8_config.yaml";

    public event Action<string>? LogLine;

    public VolumenRunner()
    {
        // Walk upward from the executing assembly until we find
        // `volumen.py` at the repo root. Works whether the app is run
        // from csharp_app/bin/Debug/net9.0/ or from a published folder
        // placed elsewhere — but in normal dev the bin is under
        // .../csharp_app/bin/... so we climb out of csharp_app/.
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !File.Exists(Path.Combine(dir.FullName, "volumen.py")))
            dir = dir.Parent;

        VolumenRoot = dir?.FullName
            ?? throw new InvalidOperationException(
                "Could not locate the volumen repository root (no volumen.py found upward from " +
                AppContext.BaseDirectory + ")");
    }

    /// <summary>
    /// Run one demo helper for a named stage. Calls csharp_app/demo/run_stage.py
    /// (which ships with the app) to render a PNG of the cavity at that
    /// pipeline stage.
    /// </summary>
    public async Task<StepResult> RunStageAsync(string stageId)
    {
        if (string.IsNullOrEmpty(ScansFolder))
            throw new InvalidOperationException("ScansFolder not set — pick a scans folder first.");

        var demoScript = Path.Combine(VolumenRoot, "csharp_app", "demo", "run_stage.py");
        if (!File.Exists(demoScript))
            throw new FileNotFoundException(
                "Demo helper missing. Expected csharp_app/demo/run_stage.py.",
                demoScript);

        var argv = new List<string> {
            "run", "python", demoScript,
            "--run", ScansFolder,
            "--stage", stageId,
            "--config", ConfigPath,
        };
        return await ExecAsync("uv", argv);
    }

    /// <summary>
    /// Run the full pipeline and return the measured volume in mL plus
    /// the path of a final cavity PNG (for the image viewer).
    /// </summary>
    public async Task<StepResult> RunFullPipelineAsync()
    {
        if (string.IsNullOrEmpty(ScansFolder))
            throw new InvalidOperationException("ScansFolder not set.");

        return await RunStageAsync("all");
    }

    private async Task<StepResult> ExecAsync(string file, IEnumerable<string> args)
    {
        var psi = new ProcessStartInfo
        {
            FileName = file,
            WorkingDirectory = VolumenRoot,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
            CreateNoWindow = true,
        };
        foreach (var a in args) psi.ArgumentList.Add(a);

        using var proc = new Process { StartInfo = psi };
        var stdout = new StringBuilder();

        proc.OutputDataReceived += (_, e) => { if (e.Data != null) { stdout.AppendLine(e.Data); LogLine?.Invoke(e.Data); } };
        proc.ErrorDataReceived  += (_, e) => { if (e.Data != null) { stdout.AppendLine(e.Data); LogLine?.Invoke(e.Data); } };

        proc.Start();
        proc.BeginOutputReadLine();
        proc.BeginErrorReadLine();
        await proc.WaitForExitAsync();

        var text = stdout.ToString();
        var pngMatch = System.Text.RegularExpressions.Regex.Match(
            text, @"\[(?:viz|png)\][ ]+(.*?\.png)");
        var png = pngMatch.Success ? pngMatch.Groups[1].Value.Trim() : null;
        if (png != null && !Path.IsPathRooted(png))
            png = Path.Combine(VolumenRoot, png);

        var volumeMatch = System.Text.RegularExpressions.Regex.Match(
            text, @"V\s*=\s*([\d.]+)\s*mL");
        double? volume = volumeMatch.Success
            ? double.Parse(volumeMatch.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture)
            : (double?)null;

        return new StepResult(proc.ExitCode, text, png, volume);
    }
}

public record StepResult(int ExitCode, string Stdout, string? PngPath, double? VolumeMl);
