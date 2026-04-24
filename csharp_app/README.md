# Kontakt Volumen — desktop demo app (Avalonia / C# / .NET 9)

A cross-platform desktop UI that wraps the [`volumen`](..) Python pipeline.
Lets you pick a scans folder, step through the measurement pipeline, and
see the cavity cloud + measured volume at each stage, all inside one
branded window.

Designed for live demonstration of how 3D-scan → volume measurement
works. Runs natively on Linux (and, if you ever need it, on macOS and
Windows too — same codebase).

## What it looks like

Top bar: Kontakt logo + real-time measured volume.
Left pane: pick-folder button, pipeline steps, and a "Run full pipeline"
button.
Right pane: image viewer that auto-refreshes as each stage completes,
status line, scrolling log.

## Architecture

```
┌──────────────────────┐      ┌──────────────────────────────────┐
│  Avalonia UI (C#)    │──────▶  csharp_app/demo/run_stage.py    │
│  - MVVM view models  │ subprocess   (uv run python …)          │
│  - folder picker     │◀──── stdout + *.png in demo/out/        │
│  - image viewer      │                                          │
│  - log tail          │      ┌──────────────────────────────────┐
│                      │      │  Python pipeline (lib/volume.py, │
│                      │      │  lib/merge_marker.py, …)         │
└──────────────────────┘      └──────────────────────────────────┘
```

The C# app is a thin orchestrator; it never re-implements point-cloud
math. Each UI action shells out to `csharp_app/demo/run_stage.py` which
drives the same code in `lib/` that `volumen.py measure` uses.

## One-time setup

### 1. Create the dotnet conda env

We keep .NET isolated in a dedicated conda environment — no
system-wide install.

```bash
conda create -n volumen_csharp -c conda-forge -y dotnet-sdk=9.0
```

### 2. Make sure the Python side works

From the repo root:

```bash
uv sync
uv run python volumen.py --help
```

(You must have `uv` installed and `configs/run8_config.yaml` or another
config ready. `uv` can be installed with `pip install --user uv` or
`curl -LsSf https://astral.sh/uv/install.sh | sh`.)

### 3. Build the C# app

```bash
conda run -n volumen_csharp dotnet build csharp_app/
```

## Run

From the repo root:

```bash
conda run -n volumen_csharp dotnet run --project csharp_app/
```

The app window opens. Workflow:

1. Click **Pick scans folder…** and select a directory with
   `mark_sc*.ply` files (e.g. a subdirectory of `../20260414_sve/`).
   The app verifies the folder and reports how many scans it found.
2. Optionally edit the **Config YAML** path — defaults to
   `configs/run8_config.yaml`.
3. Click any **Run step** button to see the cavity cloud at that
   pipeline stage (merge → align + crop → reference filter → DBSCAN →
   MAD), OR click **▶ Run full pipeline** to go end-to-end and display
   the final cavity + measured volume in the header bar.

## Files

```
csharp_app/
├── KontaktVolumen.csproj    # .NET 9 + Avalonia 12 + Svg.Skia + CommunityToolkit.Mvvm
├── App.axaml / .cs           # application bootstrap, theme, view-locator
├── Program.cs                # Main() — standard Avalonia entry
├── Views/MainWindow.axaml    # UI layout (header / step pane / viewer / log)
├── ViewModels/               # MainWindowViewModel, ViewModelBase
├── Models/PipelineStep.cs    # one data class per pipeline stage
├── Services/VolumenRunner.cs # subprocess wrapper (spawns `uv run python …`)
├── Assets/kontakt_logo.svg   # Kontakt d.o.o. logo, rendered via Avalonia.Svg.Skia
├── demo/
│   ├── run_stage.py          # Python entry the C# app invokes
│   └── out/                  # PNGs produced by run_stage.py (gitignored)
└── README.md                 # this file
```

## Troubleshooting

- **"Could not locate the volumen repository root"** — the app walks
  upward from the running executable until it sees a `volumen.py`. If
  you move the binary outside the repo tree, the app can't find the
  pipeline. Keep the app's build output under `csharp_app/bin/...` (the
  default).
- **Nothing happens when you run a step** — check the log panel for
  `FileNotFoundError` on a PLY, or ensure `uv` is on your PATH. If the
  pipeline takes longer than you expect (24-scan runs), the indeterminate
  progress bar should still spin.
- **Logo doesn't render** — the SVG is loaded via `Avalonia.Svg.Skia`
  which requires the package to be restored; run `dotnet restore
  csharp_app/` once.

## License

This demo inherits the same CC BY-NC 4.0 license as the rest of the
repository. See the top-level `../LICENSE`.
