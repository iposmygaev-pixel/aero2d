using System.Diagnostics.CodeAnalysis;
using Avalonia.Controls;
using Avalonia.Platform.Storage;

namespace Aero2D.App.Services;

/// <summary>Выбор файлов для открытия и сохранения. Окно пользуется только этим интерфейсом (в тестах — подмена).</summary>
public interface IFileDialogs
{
    /// <summary>Путь к существующему файлу или null (отказ). patterns — маски, например «*.a2d».</summary>
    Task<string?> OpenAsync(string title, string filterName, params string[] patterns);
    /// <summary>Путь для записи или null (отказ).</summary>
    Task<string?> SaveAsync(string title, string suggestedName, string ext, string? filterName = null);
}

/// <summary>Системные диалоги Avalonia (StorageProvider окна). Без дисплея не открываются — в тестах подменяются.</summary>
[ExcludeFromCodeCoverage]
public sealed class SystemFileDialogs : IFileDialogs
{
    private readonly TopLevel _owner;
    public SystemFileDialogs(TopLevel owner) => _owner = owner;

    public async Task<string?> OpenAsync(string title, string filterName, params string[] patterns)
    {
        var files = await _owner.StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = title,
            FileTypeFilter = new[] { new FilePickerFileType(filterName) { Patterns = patterns }, FilePickerFileTypes.All },
        });
        return files.FirstOrDefault()?.TryGetLocalPath();
    }

    public async Task<string?> SaveAsync(string title, string suggestedName, string ext, string? filterName = null)
    {
        var f = await _owner.StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = title, SuggestedFileName = suggestedName + "." + ext, DefaultExtension = ext,
            FileTypeChoices = new[] { new FilePickerFileType(filterName ?? ext.ToUpperInvariant()) { Patterns = new[] { "*." + ext } } },
        });
        return f?.TryGetLocalPath();
    }
}
