using System.Text;
using Aero2D.Core.Case;

// Пакетный режим Aero2D: выполнение сценария без графического окна.
Console.OutputEncoding = Encoding.UTF8;
if (args.Length == 0 || args[0] is "-h" or "--help" or "help")
{
    Console.WriteLine("Aero2D — пакетный режим.\n" +
        "Запуск: aero2d-batch СЦЕНАРИЙ.txt        — выполнить сценарий\n" +
        "        aero2d-batch -c \"команда; …\"      — команды из строки (разделитель «;»)\n" +
        "        aero2d-batch --quiet …              — без печати невязок\n");
    Console.WriteLine(new BatchRunner(_ => { }).Help());
    return args.Length == 0 ? 1 : 0;
}
using var cts = new CancellationTokenSource();
Console.CancelKeyPress += (_, e) => { e.Cancel = true; cts.Cancel(); Console.Error.WriteLine("Остановка…"); };
var list = args.ToList();
var runner = new BatchRunner { Cancellation = cts.Token };
if (list.Remove("--quiet")) runner.LogEvery = 0;
try
{
    if (list.Count >= 2 && list[0] == "-c") runner.RunScript(string.Join(' ', list.Skip(1)).Replace(';', '\n'));
    else runner.RunFile(list[0]);
    return 0;
}
catch (BatchException ex) { Console.Error.WriteLine("Ошибка. " + ex.Message); return 2; }
catch (OperationCanceledException) { Console.Error.WriteLine("Прервано."); return 3; }
catch (FileNotFoundException ex) { Console.Error.WriteLine("Файл не найден: " + ex.FileName); return 2; }
