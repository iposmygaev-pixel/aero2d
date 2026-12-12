using Aero2D.Core.Case;

namespace Aero2D.Tests;

/// <summary>Общие заготовки тестов: шаблон с огрублённой структурированной сеткой, сетка построена.</summary>
internal static class Cases
{
    /// <summary>Шаблон <paramref name="id"/> с сеткой surface × layers (след — wake узлов), сетка и опорные величины готовы.</summary>
    public static Project Structured(string id, int surface, int layers, int wake)
    {
        var p = CaseTemplates.Find(id) is { } t ? t.Create() : throw new ArgumentException($"Нет шаблона «{id}»");
        p.Structured.SurfacePoints = surface; p.Structured.NormalLayers = layers; p.Structured.WakePoints = wake;
        p.PrepareMesh();
        return p;
    }
}
