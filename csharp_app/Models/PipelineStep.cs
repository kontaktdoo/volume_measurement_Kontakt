using System.Collections.Generic;

namespace KontaktVolumen.Models;

/// <summary>
/// One logical stage of the volumen pipeline that the demo app can run
/// and visualize. Each step maps to one or more subprocess calls into the
/// Python pipeline (volumen.py or a dedicated tmp/*.py script) and a
/// displayable artifact (PNG / text / 3D launch).
/// </summary>
public class PipelineStep
{
    public required string Id { get; init; }
    public required string Title { get; init; }
    public required string Description { get; init; }
    public string? ArtifactPng { get; set; }
    public string? LogSnippet { get; set; }
    public bool IsRunning { get; set; }
    public bool IsDone { get; set; }

    public static IReadOnlyList<PipelineStep> DefaultSteps() => new[]
    {
        new PipelineStep {
            Id = "merge",
            Title = "1. Merge scans (marker frame)",
            Description = "Concatenate mark_sc*.ply in the marker-plate coordinate frame. No scan-to-scan ICP.",
        },
        new PipelineStep {
            Id = "align",
            Title = "2. Plane align + crop",
            Description = "Rotate so the picked top plane is at z≈0; discard everything outside the AABB crop.",
        },
        new PipelineStep {
            Id = "ref",
            Title = "3. Reference shape filter",
            Description = "ICP-align to the reference cavity PLY, drop points >2 mm from any ref point.",
        },
        new PipelineStep {
            Id = "dbscan",
            Title = "4. DBSCAN largest cluster",
            Description = "Keep the largest connected point cluster; remove isolated noise islands.",
        },
        new PipelineStep {
            Id = "mad",
            Title = "5. MAD spike filter",
            Description = "Per-point Z-outlier rejection against 30 XY-nearest neighbours at k=3.",
        },
        new PipelineStep {
            Id = "volume",
            Title = "6. Volume integration",
            Description = "Delaunay triangulation of XY, integrate Σ|z|·area over the cavity. Output mL.",
        },
    };
}
