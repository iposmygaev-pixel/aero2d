using Aero2D.Core.Conjugate;

namespace Aero2D.Core.Solvers;

// Сопряжённый теплообмен: условия на гранях стенок от твёрдых тел.
public sealed partial class FvSolver
{
    private ConjugateHeat? _cht;
    private WallHeat[]? _faceHeat;
    private bool[]? _faceHeatSet;

    /// <summary>Твёрдые тела сопряжённого теплообмена (null — нет или расчёт ещё не начат).</summary>
    public ConjugateHeat? Conjugate => _cht;

    /// <summary>Зоны стенок, внутри которых решается теплопроводность (включённые твёрдые тела).</summary>
    private IEnumerable<SolidZone> ActiveSolids => Setup.Solids.Where(z => z.Enabled);

    /// <summary>Температура набегающего потока (состояние дальнего поля или входа), К.</summary>
    public double FreestreamTemperature => Flow.Temperature(_qFree);

    /// <summary>Задать тепловое условие на граничной грани стенки (заменяет условие зоны).</summary>
    public void SetFaceHeat(int f, WallHeat heat)
    {
        int nb = _nf - Mesh.InternalFaceCount;
        _faceHeat ??= new WallHeat[nb];
        _faceHeatSet ??= new bool[nb];
        _faceHeat[f - Mesh.InternalFaceCount] = heat;
        _faceHeatSet[f - Mesh.InternalFaceCount] = true;
    }

    /// <summary>Тепловое условие на грани: заданное для грани (сопряжение) или условие зоны.</summary>
    internal WallHeat FaceHeat(int f, IBoundaryHandler? bh)
    {
        if (_faceHeatSet != null && f >= Mesh.InternalFaceCount && _faceHeatSet[f - Mesh.InternalFaceCount])
            return _faceHeat![f - Mesh.InternalFaceCount];
        return bh?.Heat ?? WallHeat.Computed;
    }

    /// <summary>Решить теплопроводность в телах по текущему полю и обновить условия стенок (перед итерацией).</summary>
    private void UpdateConjugate()
    {
        if (!SolvesEnergy || !_viscous || !ActiveSolids.Any()) return;
        if (_cht == null)
        {
            var zone = ActiveSolids.First().Zone;
            var bc = Setup.Bc(zone);
            double t0 = bc is { Thermal: WallThermal.Temperature } ? bc.WallTemperature : Setup.Reference.Temperature;
            if (!(t0 > 0)) t0 = TemperatureAt(0);
            _cht = new ConjugateHeat(this, ActiveSolids, t0);
        }
        _cht.Update();
    }

    /// <summary>Сбросить твёрдые тела (новая сетка тела и начальная температура при следующей итерации).</summary>
    public void ResetConjugate() { _cht = null; _faceHeat = null; _faceHeatSet = null; }
}
