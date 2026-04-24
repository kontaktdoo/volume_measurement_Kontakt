using System;
using System.Collections.ObjectModel;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Media.Imaging;
using Avalonia.Platform.Storage;
using Avalonia.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using KontaktVolumen.Models;
using KontaktVolumen.Services;

namespace KontaktVolumen.ViewModels;

public partial class MainWindowViewModel : ViewModelBase
{
    private readonly VolumenRunner _runner = new();

    public MainWindowViewModel()
    {
        Steps = new ObservableCollection<PipelineStep>(PipelineStep.DefaultSteps());
        _runner.LogLine += line => Dispatcher.UIThread.Invoke(() => AppendLog(line));
        ConfigPath = _runner.ConfigPath;
        StatusText = $"Ready — repo: {_runner.VolumenRoot}";
    }

    public ObservableCollection<PipelineStep> Steps { get; }

    [ObservableProperty] private PipelineStep? _selectedStep;
    [ObservableProperty] private string _scansFolder = string.Empty;
    [ObservableProperty] private string _configPath = string.Empty;
    [ObservableProperty] private string _statusText = string.Empty;
    [ObservableProperty] private string _logText = string.Empty;
    [ObservableProperty] private Bitmap? _artifactImage;
    [ObservableProperty] private string? _volumeResult;
    [ObservableProperty] private bool _isBusy;

    [RelayCommand]
    private async Task PickScansFolderAsync()
    {
        var top = (Application.Current?.ApplicationLifetime
            as IClassicDesktopStyleApplicationLifetime)?.MainWindow;
        if (top is null) return;

        var picked = await top.StorageProvider.OpenFolderPickerAsync(new FolderPickerOpenOptions
        {
            Title = "Select scans folder (contains mark_sc*.ply)",
            AllowMultiple = false,
        });
        var dir = picked.FirstOrDefault();
        if (dir is null) return;

        var path = dir.Path.LocalPath;
        ScansFolder = path;
        _runner.ScansFolder = path;

        int n = Directory.Exists(path)
            ? Directory.GetFiles(path, "mark_sc*.ply").Length
            : 0;
        StatusText = n > 0
            ? $"Picked {path} — {n} scans found"
            : $"Picked {path} — WARNING: no mark_sc*.ply files here";
        AppendLog(StatusText);
    }

    [RelayCommand]
    private async Task RunStepAsync(PipelineStep? step)
    {
        if (step is null || IsBusy) return;
        if (string.IsNullOrEmpty(ScansFolder))
        {
            StatusText = "Select a scans folder first.";
            return;
        }

        IsBusy = true;
        step.IsRunning = true;
        SelectedStep = step;
        StatusText = $"Running {step.Title}...";
        AppendLog($"\n=== {step.Title} ===");

        try
        {
            _runner.ConfigPath = ConfigPath;
            var res = await _runner.RunStageAsync(step.Id);
            step.IsDone = res.ExitCode == 0;
            step.ArtifactPng = res.PngPath;
            if (res.PngPath != null && File.Exists(res.PngPath))
                ArtifactImage = new Bitmap(res.PngPath);
            if (res.VolumeMl.HasValue)
                VolumeResult = $"V = {res.VolumeMl.Value:F3} mL";
            StatusText = step.IsDone ? $"{step.Title} done" : $"{step.Title} failed (exit {res.ExitCode})";
        }
        catch (Exception ex)
        {
            StatusText = $"Error: {ex.Message}";
            AppendLog(ex.ToString());
        }
        finally
        {
            step.IsRunning = false;
            IsBusy = false;
        }
    }

    [RelayCommand]
    private async Task RunFullPipelineAsync()
    {
        if (IsBusy) return;
        if (string.IsNullOrEmpty(ScansFolder))
        {
            StatusText = "Select a scans folder first.";
            return;
        }

        IsBusy = true;
        StatusText = "Running full pipeline (volumen.py measure)...";
        AppendLog("\n=== FULL PIPELINE ===");

        try
        {
            _runner.ConfigPath = ConfigPath;
            var res = await _runner.RunFullPipelineAsync();
            if (res.VolumeMl.HasValue)
            {
                VolumeResult = $"V = {res.VolumeMl.Value:F3} mL";
                StatusText = $"Measured {VolumeResult}";
            }
            else
            {
                StatusText = res.ExitCode == 0 ? "Completed (no volume parsed)" : $"Failed (exit {res.ExitCode})";
            }
            if (res.PngPath != null && File.Exists(res.PngPath))
                ArtifactImage = new Bitmap(res.PngPath);
        }
        catch (Exception ex)
        {
            StatusText = $"Error: {ex.Message}";
            AppendLog(ex.ToString());
        }
        finally
        {
            IsBusy = false;
        }
    }

    [RelayCommand]
    private void ClearLog() => LogText = string.Empty;

    private void AppendLog(string line)
    {
        LogText += line + Environment.NewLine;
    }
}
