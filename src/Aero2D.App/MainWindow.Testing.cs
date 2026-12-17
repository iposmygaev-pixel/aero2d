using Aero2D.Core.Case;
using Avalonia.Controls;

namespace Aero2D.App;

// Точки входа для автоматических тестов интерфейса (Aero2D.App.Tests): те же действия, что из ленты, дерева и консоли.
public partial class MainWindow
{
    internal Project CurrentProject => _p;
    internal string ConsoleLog => _log.ToString();
    internal string CurrentPage => _currentPage;
    internal bool IsBusy => _busy;
    internal string StatusLine => StatusText.Text ?? "";

    /// <summary>Выполнить строку консоли.</summary>
    internal Task Execute(string line) => RunCommand(line);

    /// <summary>Открыть страницу дерева проекта по метке.</summary>
    internal void Open(string tag) => ShowPage(tag);

    /// <summary>Метки всех узлов дерева проекта (в порядке обхода).</summary>
    internal List<string> OutlineTags()
    {
        var tags = new List<string>();
        void Walk(IEnumerable<object?> items)
        {
            foreach (var o in items)
                if (o is TreeViewItem t)
                {
                    if (t.Tag is string s) tags.Add(s);
                    Walk(t.Items);
                }
        }
        Walk(Outline.Items);
        return tags;
    }

    /// <summary>Подписи элементов панели задач текущей страницы (заголовки, поля, кнопки).</summary>
    internal List<string> TaskPanelTexts()
    {
        var texts = new List<string> { TaskTitle.Text ?? "" };
        void Walk(Avalonia.LogicalTree.ILogical c)
        {
            switch (c)
            {
                case TextBlock tb when tb.Text != null: texts.Add(tb.Text); break;
                case Button { Content: string s }: texts.Add(s); break;
            }
            foreach (var ch in c.LogicalChildren) Walk(ch);
        }
        Walk(TaskPanel);
        return texts;
    }

    internal Views.Ribbon RibbonControl => RibbonBar;
    internal StackPanel TaskPanelControl => TaskPanel;
    internal string TaskTitleText => TaskTitle.Text ?? "";

    /// <summary>Перестроить дерево проекта (как после изменения проекта).</summary>
    internal void RebuildOutline() => BuildOutline();

    /// <summary>Текущая ширина колонки дерева.</summary>
    internal double OutlineColumnWidth => MainColumns.ColumnDefinitions[0].Width.Value;

    /// <summary>Как будто пользователь перетащил разделитель дерева.</summary>
    internal void SetOutlineWidthByUser(double w) { MainColumns.ColumnDefinitions[0].Width = new GridLength(w); _outlineWidthByUser = true; }

    /// <summary>Всплывающие подсказки узлов дерева (полное название и состояние).</summary>
    internal List<string> OutlineTips()
    {
        var tips = new List<string>();
        void Walk(IEnumerable<object?> items)
        {
            foreach (var o in items)
                if (o is TreeViewItem t)
                {
                    if (t.Header is Control h && ToolTip.GetTip(h) is string tip) tips.Add(tip);
                    Walk(t.Items);
                }
        }
        Walk(Outline.Items);
        return tips;
    }

    internal Task NewFromTemplateAsync(string name)
    {
        NewFromTemplate(CaseTemplates.Find(name) ?? throw new ArgumentException(name));
        return Task.CompletedTask;
    }

    internal Task SaveAsync(string path) => SaveTo(path);
    internal Task OpenAsync(string path) => OpenFile(path);
    internal Task ExportAsync(string what, string path) => ExportTo(what, path);
    internal void ApplyOptimized() => ApplyOptimizedShape();
    internal void Undo() => UndoRedo(false);
    internal void Redo() => UndoRedo(true);
    internal bool Dirty => IsDirty();
    internal Task ShowManualAsync() => ShowManual();
    internal Task AboutAsync() => About();
    internal Task<int> AskAsync(string title, string text, params string[] buttons) => Ask(title, text, buttons);
    internal Task<bool> ConfirmDiscardAsync() => ConfirmDiscard();
    internal Aero2D.Core.Case.Autosave AutosaveService { get => _autosave; set => _autosave = value; }
    internal Task<bool> OfferRecoveryAsync() => OfferRecovery();
    internal Aero2D.Core.Case.JobQueue Queue => _queue;
    internal Aero2D.Core.Case.WizardSettings Wizard => _wizard;
    internal Task CreateFromWizardAsync(bool mesh) => CreateFromWizard(mesh);
    internal string? ProjectPath => _path;
    internal Views.GraphicsView GraphicsControl => Graphics;
    internal Views.PlotView XyPlotControl => XyPlot;
    internal IEnumerable<Views.PlotView> AllPlots => new[] { ResidualPlot, XyPlot, ForcePlot };
    internal string CursorText => StatusCursor.Text ?? "";
    internal Aero2D.Core.Post.IntegralResult? LastIntegral => _lastIntegral;
    internal int ViewTab { get => ViewTabs.SelectedIndex; set => ViewTabs.SelectedIndex = value; }
    internal void SaveImageTo(string path) => SaveControlPng(Graphics, path, 1);
}
