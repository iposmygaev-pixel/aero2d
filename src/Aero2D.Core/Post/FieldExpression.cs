using System.Globalization;
using System.Text;
using Aero2D.Core.Mesh;
using Aero2D.Core.Solvers;

namespace Aero2D.Core.Post;

/// <summary>Пользовательское поле (калькулятор полей): имя и выражение через величины решения.</summary>
public sealed class CustomField
{
    public string Name { get; set; } = "";
    public string Expression { get; set; } = "";
    /// <summary>Единица измерения для подписи (необязательно).</summary>
    public string Unit { get; set; } = "";

    public CustomField() { }
    public CustomField(string name, string expression, string unit = "") { Name = name; Expression = expression; Unit = unit; }

    /// <summary>Подпись для контуров и графиков: имя, единица.</summary>
    public string Title => string.IsNullOrWhiteSpace(Unit) ? Name : $"{Name}, {Unit}";
}

/// <summary>
/// Выражение калькулятора полей: числа, переменные решения (p, cp, u, v, mach, rho, t…), координаты, опорные величины,
/// пользовательские поля, операции + − * / ^, сравнения (1 — истина, 0 — ложь), функции (sqrt, abs, exp, ln, sin…,
/// min, max, if, ddx, ddy). Вычисляется сразу для всех ячеек (или для набора ячеек — для зондов и интегралов).
/// Имена — без учёта регистра.
/// </summary>
public sealed class FieldExpression
{
    public string Text { get; }
    private readonly Node _root;

    private FieldExpression(string text, Node root) { Text = text; _root = root; }

    // ================= словарь =================

    /// <summary>Переменные в ячейках: имя → (величина решения или метрика сетки, описание).</summary>
    public static readonly IReadOnlyDictionary<string, (FieldKind? Kind, string Description)> CellVariables =
        new Dictionary<string, (FieldKind?, string)>(StringComparer.OrdinalIgnoreCase)
        {
            ["p"] = (FieldKind.StaticPressure, "статическое давление, Па"),
            ["cp"] = (FieldKind.PressureCoefficient, "коэффициент давления"),
            ["p0"] = (FieldKind.TotalPressure, "полное давление, Па"),
            ["u"] = (FieldKind.VelocityX, "скорость по x, м/с"),
            ["v"] = (FieldKind.VelocityY, "скорость по y, м/с"),
            ["vmag"] = (FieldKind.VelocityMagnitude, "модуль скорости, м/с"),
            ["mach"] = (FieldKind.Mach, "число Маха"),
            ["rho"] = (FieldKind.Density, "плотность, кг/м³"),
            ["t"] = (FieldKind.Temperature, "температура, К"),
            ["vort"] = (FieldKind.Vorticity, "завихренность, 1/с"),
            ["mut"] = (FieldKind.TurbulentViscosityRatio, "отношение μt/μ"),
            ["k"] = (FieldKind.TurbulentKineticEnergy, "кинетическая энергия турбулентности, м²/с²"),
            ["omega"] = (FieldKind.SpecificDissipationRate, "удельная скорость диссипации ω, 1/с"),
            ["epsilon"] = (FieldKind.TurbulentDissipation, "скорость диссипации ε, м²/с³"),
            ["intermittency"] = (FieldKind.Intermittency, "перемежаемость γ"),
            ["retheta"] = (FieldKind.TransitionReynolds, "Re_θt начала перехода"),
            ["walldist"] = (FieldKind.WallDistance, "расстояние до стенки, м"),
            ["oq"] = (FieldKind.CellOrthogonalQuality, "ортогональное качество ячейки"),
            ["skew"] = (FieldKind.CellSkewness, "скошенность ячейки"),
            ["ar"] = (FieldKind.CellAspectRatio, "удлинение ячейки"),
            ["area"] = (FieldKind.CellArea, "площадь ячейки, м²"),
            ["x"] = (null, "координата x центра ячейки, м"),
            ["y"] = (null, "координата y центра ячейки, м"),
            ["mu"] = (null, "динамическая вязкость, Па·с"),
        };

    /// <summary>Переменные граней — только в интегралах по зоне и по линии: компоненты единичной нормали.</summary>
    public static readonly IReadOnlyDictionary<string, string> FaceVariables = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase)
    {
        ["nx"] = "x-компонента единичной нормали (из области — у зоны, вправо от направления линии — у линии)",
        ["ny"] = "y-компонента единичной нормали",
    };

    /// <summary>Постоянные: число π и опорные величины расчёта.</summary>
    public static readonly IReadOnlyDictionary<string, string> Constants = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase)
    {
        ["pi"] = "число π",
        ["p_inf"] = "опорное давление, Па", ["rho_inf"] = "опорная плотность, кг/м³", ["v_inf"] = "опорная скорость, м/с",
        ["t_inf"] = "опорная температура, К", ["q_inf"] = "скоростной напор ½ρV², Па", ["mach_inf"] = "опорное число Маха",
        ["l_ref"] = "опорная длина, м", ["gamma"] = "показатель адиабаты", ["r_gas"] = "газовая постоянная, Дж/(кг·К)",
    };

    /// <summary>Функции: имя → (наименьшее, наибольшее число аргументов, описание).</summary>
    public static readonly IReadOnlyDictionary<string, (int Min, int Max, string Description)> Functions =
        new Dictionary<string, (int, int, string)>(StringComparer.OrdinalIgnoreCase)
        {
            ["sqrt"] = (1, 1, "корень"), ["abs"] = (1, 1, "модуль"), ["exp"] = (1, 1, "экспонента"),
            ["ln"] = (1, 1, "натуральный логарифм"), ["log"] = (1, 1, "натуральный логарифм"), ["log10"] = (1, 1, "десятичный логарифм"),
            ["sin"] = (1, 1, "синус"), ["cos"] = (1, 1, "косинус"), ["tan"] = (1, 1, "тангенс"),
            ["asin"] = (1, 1, "арксинус"), ["acos"] = (1, 1, "арккосинус"), ["atan"] = (1, 1, "арктангенс"),
            ["atan2"] = (2, 2, "atan2(y, x)"), ["sinh"] = (1, 1, "гиперболический синус"), ["cosh"] = (1, 1, "гиперболический косинус"),
            ["tanh"] = (1, 1, "гиперболический тангенс"), ["sign"] = (1, 1, "знак"), ["floor"] = (1, 1, "округление вниз"),
            ["ceil"] = (1, 1, "округление вверх"), ["round"] = (1, 1, "округление"), ["pow"] = (2, 2, "pow(a, b) = a^b"),
            ["min"] = (2, 16, "наименьшее"), ["max"] = (2, 16, "наибольшее"), ["clamp"] = (3, 3, "clamp(x, a, b)"),
            ["if"] = (3, 3, "if(условие, а, б): а, где условие ≠ 0"),
            ["ddx"] = (1, 1, "производная по x (МНК по шаблону решателя)"), ["ddy"] = (1, 1, "производная по y"),
        };

    /// <summary>Имя занято встроенной переменной, постоянной или функцией.</summary>
    public static bool IsReserved(string name) =>
        CellVariables.ContainsKey(name) || FaceVariables.ContainsKey(name) || Constants.ContainsKey(name) || Functions.ContainsKey(name);

    /// <summary>Допустимое имя пользовательского поля: буква, затем буквы, цифры, «_»; не встроенное.</summary>
    public static string? NameError(string name)
    {
        if (string.IsNullOrWhiteSpace(name)) return "Имя поля не задано";
        if (!(char.IsLetter(name[0]) || name[0] == '_') || name.Any(ch => !(char.IsLetterOrDigit(ch) || ch == '_')))
            return $"Имя «{name}»: допустимы буквы, цифры и «_», первая — буква";
        if (IsReserved(name)) return $"Имя «{name}» занято встроенной величиной или функцией";
        return null;
    }

    // ================= разбор =================

    /// <summary>
    /// Разобрать выражение. <paramref name="isCustom"/> — есть ли пользовательское поле с таким именем (null — нет полей).
    /// Ошибка разбора — <see cref="FormatException"/> с позицией.
    /// </summary>
    public static FieldExpression Parse(string text, Func<string, bool>? isCustom = null)
    {
        if (string.IsNullOrWhiteSpace(text)) throw new FormatException("Выражение пустое");
        var p = new Parser(text, isCustom ?? (_ => false));
        var root = p.ParseExpression();
        p.Expect(TokenKind.End);
        return new FieldExpression(text, root);
    }

    /// <summary>Проверить выражение: null — правильное, иначе текст ошибки.</summary>
    public static string? Check(string text, Func<string, bool>? isCustom = null)
    {
        try { Parse(text, isCustom); return null; }
        catch (FormatException e) { return e.Message; }
    }

    /// <summary>Имена, на которые ссылается выражение (переменные, постоянные, поля), в нижнем регистре.</summary>
    public IReadOnlyCollection<string> Names
    {
        get
        {
            var set = new SortedSet<string>(StringComparer.Ordinal);
            void Walk(Node n)
            {
                switch (n)
                {
                    case VarNode v: set.Add(v.Name); break;
                    case UnaryNode u: Walk(u.A); break;
                    case BinaryNode b: Walk(b.A); Walk(b.B); break;
                    case CallNode c: foreach (var a in c.Args) Walk(a); break;
                }
            }
            Walk(_root);
            return set;
        }
    }

    /// <summary>Выражение использует производные (ddx, ddy) — вычисляется по всей сетке.</summary>
    public bool UsesDerivatives
    {
        get
        {
            bool Walk(Node n) => n switch
            {
                CallNode c => c.Name is "ddx" or "ddy" || c.Args.Any(Walk),
                UnaryNode u => Walk(u.A),
                BinaryNode b => Walk(b.A) || Walk(b.B),
                _ => false,
            };
            return Walk(_root);
        }
    }

    /// <summary>Значения выражения в точках контекста (ячейках сетки или их наборе).</summary>
    public double[] Evaluate(FieldContext ctx)
    {
        var v = Eval(_root, ctx);
        if (v.A != null) return v.A;
        var r = new double[ctx.Count];
        Array.Fill(r, v.S);
        return r;
    }

    // ================= дерево =================

    private abstract record Node;
    private sealed record NumNode(double V) : Node;
    private sealed record VarNode(string Name) : Node;
    private sealed record UnaryNode(char Op, Node A) : Node;
    private sealed record BinaryNode(string Op, Node A, Node B) : Node;
    private sealed record CallNode(string Name, Node[] Args) : Node;

    /// <summary>Значение узла: постоянная (A = null) или массив по точкам.</summary>
    private readonly record struct Val(double S, double[]? A)
    {
        public double this[int i] => A?[i] ?? S;
    }

    private static Val Map(Val a, int n, Func<double, double> f)
    {
        if (a.A == null) return new Val(f(a.S), null);
        var r = new double[n];
        for (int i = 0; i < n; i++) r[i] = f(a.A[i]);
        return new Val(0, r);
    }

    private static Val Map2(Val a, Val b, int n, Func<double, double, double> f)
    {
        if (a.A == null && b.A == null) return new Val(f(a.S, b.S), null);
        var r = new double[n];
        for (int i = 0; i < n; i++) r[i] = f(a[i], b[i]);
        return new Val(0, r);
    }

    private static Val Eval(Node node, FieldContext ctx)
    {
        int n = ctx.Count;
        switch (node)
        {
            case NumNode num: return new Val(num.V, null);
            case VarNode v:
                if (ctx.Constant(v.Name) is { } c) return new Val(c, null);
                return new Val(0, ctx.Variable(v.Name));
            case UnaryNode u:
            {
                var a = Eval(u.A, ctx);
                return u.Op switch { '-' => Map(a, n, x => -x), '!' => Map(a, n, x => x == 0 ? 1 : 0), _ => a };
            }
            case BinaryNode b:
            {
                var a = Eval(b.A, ctx); var c2 = Eval(b.B, ctx);
                return b.Op switch
                {
                    "+" => Map2(a, c2, n, (x, y) => x + y),
                    "-" => Map2(a, c2, n, (x, y) => x - y),
                    "*" => Map2(a, c2, n, (x, y) => x * y),
                    "/" => Map2(a, c2, n, (x, y) => x / y),
                    "^" => Map2(a, c2, n, Pow),
                    "<" => Map2(a, c2, n, (x, y) => x < y ? 1 : 0),
                    "<=" => Map2(a, c2, n, (x, y) => x <= y ? 1 : 0),
                    ">" => Map2(a, c2, n, (x, y) => x > y ? 1 : 0),
                    ">=" => Map2(a, c2, n, (x, y) => x >= y ? 1 : 0),
                    "==" => Map2(a, c2, n, (x, y) => x == y ? 1 : 0),
                    "!=" => Map2(a, c2, n, (x, y) => x != y ? 1 : 0),
                    "&&" => Map2(a, c2, n, (x, y) => x != 0 && y != 0 ? 1 : 0),
                    "||" => Map2(a, c2, n, (x, y) => x != 0 || y != 0 ? 1 : 0),
                    _ => throw new InvalidOperationException(b.Op),
                };
            }
            case CallNode call: return Call(call, ctx);
            default: throw new InvalidOperationException();
        }
    }

    /// <summary>Степень: целый показатель — умножением (точно и для отрицательного основания).</summary>
    private static double Pow(double x, double y) =>
        y == 2 ? x * x : y == 3 ? x * x * x : y == 1 ? x : y == 0.5 ? Math.Sqrt(x) : Math.Pow(x, y);

    private static Val Call(CallNode call, FieldContext ctx)
    {
        int n = ctx.Count;
        if (call.Name is "ddx" or "ddy")
        {
            var g = ctx.Derivative(full => Eval(call.Args[0], full) is var v && v.A != null ? v.A : Filled(v.S, full.Count), call.Name == "ddx");
            return new Val(0, g);
        }
        var a = call.Args.Select(x => Eval(x, ctx)).ToArray();
        return call.Name switch
        {
            "sqrt" => Map(a[0], n, Math.Sqrt),
            "abs" => Map(a[0], n, Math.Abs),
            "exp" => Map(a[0], n, Math.Exp),
            "ln" or "log" => Map(a[0], n, Math.Log),
            "log10" => Map(a[0], n, Math.Log10),
            "sin" => Map(a[0], n, Math.Sin),
            "cos" => Map(a[0], n, Math.Cos),
            "tan" => Map(a[0], n, Math.Tan),
            "asin" => Map(a[0], n, Math.Asin),
            "acos" => Map(a[0], n, Math.Acos),
            "atan" => Map(a[0], n, Math.Atan),
            "sinh" => Map(a[0], n, Math.Sinh),
            "cosh" => Map(a[0], n, Math.Cosh),
            "tanh" => Map(a[0], n, Math.Tanh),
            "sign" => Map(a[0], n, x => double.IsNaN(x) ? x : Math.Sign(x)),
            "floor" => Map(a[0], n, Math.Floor),
            "ceil" => Map(a[0], n, Math.Ceiling),
            "round" => Map(a[0], n, x => Math.Round(x, MidpointRounding.AwayFromZero)),
            "atan2" => Map2(a[0], a[1], n, Math.Atan2),
            "pow" => Map2(a[0], a[1], n, Pow),
            "min" => a.Skip(1).Aggregate(a[0], (s, x) => Map2(s, x, n, Math.Min)),
            "max" => a.Skip(1).Aggregate(a[0], (s, x) => Map2(s, x, n, Math.Max)),
            "clamp" => Map2(Map2(a[0], a[1], n, Math.Max), a[2], n, Math.Min),
            "if" => If(a[0], a[1], a[2], n),
            _ => throw new InvalidOperationException(call.Name),
        };
    }

    private static Val If(Val c, Val a, Val b, int n)
    {
        if (c.A == null) return c.S != 0 ? a : b;
        var r = new double[n];
        for (int i = 0; i < n; i++) r[i] = c.A[i] != 0 ? a[i] : b[i];
        return new Val(0, r);
    }

    private static double[] Filled(double v, int n)
    {
        var r = new double[n];
        Array.Fill(r, v);
        return r;
    }

    // ================= лексер и парсер =================

    private enum TokenKind { Number, Name, Op, LParen, RParen, Comma, End }

    private readonly record struct Token(TokenKind Kind, string Text, double Value, int Pos);

    private sealed class Parser
    {
        private readonly string _s;
        private readonly Func<string, bool> _isCustom;
        private int _i;
        private Token _t;

        public Parser(string s, Func<string, bool> isCustom) { _s = s; _isCustom = isCustom; Next(); }

        private FormatException Error(string what, int pos) =>
            new($"Выражение «{_s}»: {what} (позиция {pos + 1})");

        private void Next()
        {
            while (_i < _s.Length && char.IsWhiteSpace(_s[_i])) _i++;
            int start = _i;
            if (_i >= _s.Length) { _t = new Token(TokenKind.End, "", 0, start); return; }
            char ch = _s[_i];
            if (char.IsDigit(ch) || (ch == '.' && _i + 1 < _s.Length && char.IsDigit(_s[_i + 1])))
            {
                while (_i < _s.Length && (char.IsDigit(_s[_i]) || _s[_i] == '.')) _i++;
                if (_i < _s.Length && (_s[_i] == 'e' || _s[_i] == 'E'))
                {
                    int save = _i;
                    _i++;
                    if (_i < _s.Length && (_s[_i] == '+' || _s[_i] == '-')) _i++;
                    if (_i < _s.Length && char.IsDigit(_s[_i])) { while (_i < _s.Length && char.IsDigit(_s[_i])) _i++; }
                    else _i = save;
                }
                var txt = _s[start.._i];
                if (!double.TryParse(txt, NumberStyles.Float, CultureInfo.InvariantCulture, out var v))
                    throw Error($"неверное число «{txt}»", start);
                _t = new Token(TokenKind.Number, txt, v, start);
                return;
            }
            if (char.IsLetter(ch) || ch == '_')
            {
                while (_i < _s.Length && (char.IsLetterOrDigit(_s[_i]) || _s[_i] == '_')) _i++;
                _t = new Token(TokenKind.Name, _s[start.._i], 0, start);
                return;
            }
            _i++;
            switch (ch)
            {
                case '(': _t = new Token(TokenKind.LParen, "(", 0, start); return;
                case ')': _t = new Token(TokenKind.RParen, ")", 0, start); return;
                case ',': _t = new Token(TokenKind.Comma, ",", 0, start); return;
                case '+' or '-' or '*' or '/' or '^': _t = new Token(TokenKind.Op, ch.ToString(), 0, start); return;
                case '<' or '>' or '=' or '!':
                    if (_i < _s.Length && _s[_i] == '=') { _i++; _t = new Token(TokenKind.Op, ch + "=", 0, start); return; }
                    if (ch == '=') throw Error("сравнение записывается «==»", start);
                    _t = new Token(TokenKind.Op, ch.ToString(), 0, start);
                    return;
                case '&' or '|':
                    if (_i < _s.Length && _s[_i] == ch) { _i++; _t = new Token(TokenKind.Op, new string(ch, 2), 0, start); return; }
                    throw Error($"ожидалось «{ch}{ch}»", start);
                case '×': _t = new Token(TokenKind.Op, "*", 0, start); return;
                case '−': _t = new Token(TokenKind.Op, "-", 0, start); return;
                default: throw Error($"недопустимый символ «{ch}»", start);
            }
        }

        public void Expect(TokenKind k)
        {
            if (_t.Kind == k) { Next(); return; }
            string want = k switch { TokenKind.RParen => "«)»", TokenKind.End => "конец выражения", _ => k.ToString() };
            string got = _t.Kind == TokenKind.End ? "конец выражения" : $"«{_t.Text}»";
            throw Error($"ожидалось {want}, а не {got}", _t.Pos);
        }

        private bool IsOp(params string[] ops) => _t.Kind == TokenKind.Op && ops.Contains(_t.Text);

        // уровни: || → && → сравнения → +,− → *,/ → унарные → ^ (правоассоциативная) → первичные
        public Node ParseExpression() => ParseOr();

        private Node ParseOr()
        {
            var a = ParseAnd();
            while (IsOp("||")) { Next(); a = new BinaryNode("||", a, ParseAnd()); }
            return a;
        }

        private Node ParseAnd()
        {
            var a = ParseCompare();
            while (IsOp("&&")) { Next(); a = new BinaryNode("&&", a, ParseCompare()); }
            return a;
        }

        private Node ParseCompare()
        {
            var a = ParseAdd();
            while (IsOp("<", "<=", ">", ">=", "==", "!=")) { var op = _t.Text; Next(); a = new BinaryNode(op, a, ParseAdd()); }
            return a;
        }

        private Node ParseAdd()
        {
            var a = ParseMul();
            while (IsOp("+", "-")) { var op = _t.Text; Next(); a = new BinaryNode(op, a, ParseMul()); }
            return a;
        }

        private Node ParseMul()
        {
            var a = ParseUnary();
            while (IsOp("*", "/")) { var op = _t.Text; Next(); a = new BinaryNode(op, a, ParseUnary()); }
            return a;
        }

        private Node ParseUnary()
        {
            if (IsOp("-", "+", "!"))
            {
                char op = _t.Text[0]; Next();
                var a = ParseUnary();
                return op == '-' && a is NumNode nn ? new NumNode(-nn.V) : new UnaryNode(op, a);
            }
            return ParsePower();
        }

        private Node ParsePower()
        {
            var a = ParsePrimary();
            if (IsOp("^")) { Next(); return new BinaryNode("^", a, ParseUnary()); }
            return a;
        }

        private Node ParsePrimary()
        {
            var t = _t;
            switch (t.Kind)
            {
                case TokenKind.Number: Next(); return new NumNode(t.Value);
                case TokenKind.LParen:
                {
                    Next();
                    var e = ParseExpression();
                    Expect(TokenKind.RParen);
                    return e;
                }
                case TokenKind.Name:
                {
                    Next();
                    string name = t.Text.ToLowerInvariant();
                    if (_t.Kind == TokenKind.LParen)
                    {
                        if (!Functions.TryGetValue(name, out var fn)) throw Error($"неизвестная функция «{t.Text}»", t.Pos);
                        Next();
                        var args = new List<Node>();
                        if (_t.Kind != TokenKind.RParen)
                        {
                            args.Add(ParseExpression());
                            while (_t.Kind == TokenKind.Comma) { Next(); args.Add(ParseExpression()); }
                        }
                        Expect(TokenKind.RParen);
                        if (args.Count < fn.Min || args.Count > fn.Max)
                            throw Error(fn.Min == fn.Max ? $"у функции «{name}» аргументов должно быть {fn.Min}" : $"у функции «{name}» аргументов должно быть от {fn.Min} до {fn.Max}", t.Pos);
                        return new CallNode(name, args.ToArray());
                    }
                    if (Functions.ContainsKey(name)) throw Error($"после функции «{t.Text}» нужны скобки", t.Pos);
                    if (!CellVariables.ContainsKey(name) && !FaceVariables.ContainsKey(name) && !Constants.ContainsKey(name) && !_isCustom(name))
                        throw Error($"неизвестное имя «{t.Text}»", t.Pos);
                    return new VarNode(name);
                }
                case TokenKind.End: throw Error("выражение оборвано", t.Pos);
                default: throw Error($"неожиданное «{t.Text}»", t.Pos);
            }
        }
    }
}

/// <summary>
/// Где вычисляется выражение: все ячейки сетки или набор ячеек (<see cref="Cells"/>), решение (может отсутствовать —
/// тогда доступны только метрики сетки и координаты), пользовательские поля, дополнительные переменные точек (nx, ny).
/// </summary>
public sealed class FieldContext
{
    public Mesh2D Mesh { get; }
    public FvSolver? Solver { get; }
    public IReadOnlyList<CustomField> Custom { get; }
    /// <summary>Номера ячеек (null — все ячейки по порядку).</summary>
    public int[]? Cells { get; }
    /// <summary>Переменные точек, заданные извне (nx, ny для граней и линии).</summary>
    public Dictionary<string, double[]> Extra { get; } = new(StringComparer.OrdinalIgnoreCase);

    private readonly Dictionary<string, double[]> _cache = new(StringComparer.OrdinalIgnoreCase);
    private readonly HashSet<string> _evaluating;
    private MeshQualityReport? _quality;
    private FieldContext? _full;

    public FieldContext(Mesh2D mesh, FvSolver? solver, IReadOnlyList<CustomField>? custom = null, int[]? cells = null, MeshQualityReport? quality = null)
        : this(mesh, solver, custom ?? Array.Empty<CustomField>(), cells, quality, new HashSet<string>(StringComparer.OrdinalIgnoreCase)) { }

    private FieldContext(Mesh2D mesh, FvSolver? solver, IReadOnlyList<CustomField> custom, int[]? cells, MeshQualityReport? quality, HashSet<string> evaluating)
    {
        if (solver != null && solver.Mesh != mesh) throw new ArgumentException("Решение получено на другой сетке");
        Mesh = mesh; Solver = solver; Custom = custom; Cells = cells; _quality = quality; _evaluating = evaluating;
    }

    public int Count => Cells?.Length ?? Mesh.CellCount;

    private int CellAt(int i) => Cells?[i] ?? i;

    /// <summary>Пользовательское поле по имени (без учёта регистра).</summary>
    public CustomField? FindCustom(string name) => Custom.FirstOrDefault(c => string.Equals(c.Name, name, StringComparison.OrdinalIgnoreCase));

    private FvSolver NeedSolver(string name) =>
        Solver ?? throw new InvalidOperationException($"Величина «{name}» требует решения: выполните расчёт");

    /// <summary>Значение постоянной или null, если имя — не постоянная.</summary>
    internal double? Constant(string name)
    {
        if (!FieldExpression.Constants.ContainsKey(name)) return null;
        if (name == "pi") return Math.PI;
        var s = NeedSolver(name).Setup;
        var rf = s.Reference;
        return name switch
        {
            "p_inf" => rf.Pressure,
            "rho_inf" => rf.Density,
            "v_inf" => rf.Velocity,
            "t_inf" => rf.Temperature,
            "q_inf" => rf.DynamicPressure,
            "mach_inf" => rf.Velocity / Math.Sqrt(s.Material.Gamma * s.Material.R * Math.Max(rf.Temperature, 1e-300)),
            "l_ref" => rf.Length,
            "gamma" => s.Material.Gamma,
            "r_gas" => s.Material.R,
            _ => null,
        };
    }

    /// <summary>Значения переменной в точках контекста.</summary>
    internal double[] Variable(string name)
    {
        if (_cache.TryGetValue(name, out var cached)) return cached;
        var r = Compute(name);
        _cache[name] = r;
        return r;
    }

    private double[] Compute(string name)
    {
        int n = Count;
        if (Extra.TryGetValue(name, out var extra)) return extra;
        if (FieldExpression.FaceVariables.ContainsKey(name))
            throw new InvalidOperationException($"«{name}» (нормаль) есть только в интегралах по зоне и по линии");
        var r = new double[n];
        if (FieldExpression.CellVariables.TryGetValue(name, out var cv))
        {
            if (cv.Kind is { } k)
            {
                if (Fields.NeedsSolution(k))
                {
                    var s = NeedSolver(name);
                    if (!Fields.Available(s, k)) throw new InvalidOperationException($"Величина «{name}» в этом расчёте не определена (нет такой модели)");
                    for (int i = 0; i < n; i++) r[i] = Fields.CellValue(s, k, CellAt(i));
                }
                else if (k == FieldKind.CellArea) for (int i = 0; i < n; i++) r[i] = Mesh.CellArea[CellAt(i)];
                else
                {
                    var q = _quality ??= MeshQuality.Analyze(Mesh);
                    var src = k switch { FieldKind.CellOrthogonalQuality => q.CellOrthogonalQuality, FieldKind.CellSkewness => q.CellSkewness, _ => q.CellAspectRatio };
                    for (int i = 0; i < n; i++) r[i] = src[CellAt(i)];
                }
                return r;
            }
            switch (name)
            {
                case "x": for (int i = 0; i < n; i++) r[i] = Mesh.CellCenter[CellAt(i)].X; return r;
                case "y": for (int i = 0; i < n; i++) r[i] = Mesh.CellCenter[CellAt(i)].Y; return r;
                case "mu": { var s = NeedSolver(name); for (int i = 0; i < n; i++) r[i] = s.Mu[CellAt(i)]; return r; }
            }
        }
        var cf = FindCustom(name) ?? throw new InvalidOperationException($"Неизвестное имя «{name}»");
        if (!_evaluating.Add(cf.Name)) throw new InvalidOperationException($"Поле «{cf.Name}» ссылается само на себя");
        try
        {
            var e = FieldExpression.Parse(cf.Expression, nm => FindCustom(nm) != null);
            return e.Evaluate(this);
        }
        finally { _evaluating.Remove(cf.Name); }
    }

    /// <summary>
    /// Производная выражения по x или y в точках контекста: выражение считается во всех ячейках, градиент — МНК
    /// по шаблону решателя (на границе — нулевая производная по нормали).
    /// </summary>
    internal double[] Derivative(Func<FieldContext, double[]> inner, bool dx)
    {
        var s = NeedSolver(dx ? "ddx" : "ddy");
        var full = Cells == null && Extra.Count == 0 ? this : (_full ??= new FieldContext(Mesh, Solver, Custom, null, _quality, _evaluating));
        var phi = inner(full);
        var (gx, gy) = s.CellGradient(phi);
        var g = dx ? gx : gy;
        if (Cells == null) return g;
        var r = new double[Count];
        for (int i = 0; i < r.Length; i++) r[i] = g[Cells[i]];
        return r;
    }

    /// <summary>Значения выражения во всех ячейках сетки (с проверкой разбора и ссылок на поля).</summary>
    public static double[] Evaluate(Mesh2D mesh, FvSolver? solver, IReadOnlyList<CustomField>? custom, string expression, MeshQualityReport? quality = null)
    {
        var ctx = new FieldContext(mesh, solver, custom, null, quality);
        return FieldExpression.Parse(expression, nm => ctx.FindCustom(nm) != null).Evaluate(ctx);
    }
}

/// <summary>
/// Набор пользовательских полей проекта: добавление и правка с проверкой имени, выражения, ссылок между полями
/// (без циклов) и удаление без поломки полей, которые на него ссылаются.
/// </summary>
public static class FieldCalculator
{
    private static bool Same(string a, string b) => string.Equals(a, b, StringComparison.OrdinalIgnoreCase);

    /// <summary>Поля, на которые прямо ссылается выражение поля (пустой набор, если оно не разбирается).</summary>
    public static IReadOnlyCollection<string> References(IReadOnlyList<CustomField> fields, CustomField f)
    {
        try
        {
            var names = FieldExpression.Parse(f.Expression, nm => fields.Any(c => Same(c.Name, nm))).Names;
            return names.Where(n => fields.Any(c => Same(c.Name, n)) && !FieldExpression.IsReserved(n)).ToList();
        }
        catch (FormatException) { return Array.Empty<string>(); }
    }

    /// <summary>
    /// Добавить поле или заменить поле <paramref name="replacing"/> (по имени). null — готово, иначе текст ошибки
    /// (набор при ошибке не меняется).
    /// </summary>
    public static string? Define(List<CustomField> fields, string name, string expression, string unit = "", string? replacing = null)
    {
        name = (name ?? "").Trim(); expression = (expression ?? "").Trim(); unit = (unit ?? "").Trim();
        if (FieldExpression.NameError(name) is { } ne) return ne;
        int at = replacing == null ? -1 : fields.FindIndex(c => Same(c.Name, replacing));
        if (replacing != null && at < 0) return $"Поля «{replacing}» нет";
        if (fields.Where((c, i) => i != at).Any(c => Same(c.Name, name))) return $"Поле «{name}» уже есть";
        if (at >= 0 && !Same(name, replacing!))
            foreach (var c in fields.Where((_, i) => i != at))
                if (References(fields, c).Any(r => Same(r, replacing!)))
                    return $"Поле «{replacing}» используется в «{c.Name}» — переименование сломает его";
        var trial = fields.ToList();
        var f = new CustomField(name, expression, unit);
        if (at >= 0) trial[at] = f; else trial.Add(f);
        if (FieldExpression.Check(expression, nm => trial.Any(c => Same(c.Name, nm))) is { } err) return err;
        if (CycleThrough(trial, f) is { } cyc) return $"Поля ссылаются друг на друга по кругу: {cyc}";
        if (at >= 0) fields[at] = f; else fields.Add(f);
        return null;
    }

    /// <summary>Удалить поле; ошибка, если на него ссылаются другие поля.</summary>
    public static string? Remove(List<CustomField> fields, string name)
    {
        int at = fields.FindIndex(c => Same(c.Name, name));
        if (at < 0) return $"Поля «{name}» нет";
        foreach (var c in fields.Where((_, i) => i != at))
            if (References(fields, c).Any(r => Same(r, name)))
                return $"Поле «{fields[at].Name}» используется в «{c.Name}» — сначала измените или удалите его";
        fields.RemoveAt(at);
        return null;
    }

    /// <summary>Цикл ссылок, проходящий через поле <paramref name="start"/> («a → b → a»), или null.</summary>
    private static string? CycleThrough(IReadOnlyList<CustomField> fields, CustomField start)
    {
        var path = new List<string>();
        var done = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        string? Walk(CustomField f)
        {
            if (path.Any(p => Same(p, f.Name)))
                return string.Join(" → ", path.SkipWhile(p => !Same(p, f.Name)).Append(f.Name));
            if (done.Contains(f.Name)) return null;
            path.Add(f.Name);
            foreach (var r in References(fields, f))
                if (fields.FirstOrDefault(c => Same(c.Name, r)) is { } g && Walk(g) is { } cyc) return cyc;
            path.RemoveAt(path.Count - 1);
            done.Add(f.Name);
            return null;
        }
        return Walk(start);
    }
}
