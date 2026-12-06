#!/usr/bin/env python3
"""Сводка покрытия: объединяет отчёты Cobertura (coverlet) нескольких тестовых проектов.

Строка считается покрытой, если её выполнил хотя бы один набор тестов. Печатает покрытие строк по сборкам
и файлам с наименьшим покрытием; с --min завершается с ошибкой, если общее покрытие ниже порога (в процентах).

    python3 build/coverage.py TestResults/**/coverage.cobertura.xml --min 80 [--markdown summary.md]
"""
import argparse
import glob
import os
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict


def load(paths):
    # (сборка, файл) -> {строка: попаданий}
    lines = defaultdict(dict)
    for path in paths:
        root = ET.parse(path).getroot()
        sources = [s.text or "" for s in root.iter("source")]
        for pkg in root.iter("package"):
            name = pkg.get("name")
            for cls in pkg.iter("class"):
                fn = cls.get("filename")
                if fn.endswith(".g.cs"):
                    continue  # код, созданный генераторами (регулярные выражения, XAML)
                full = next((os.path.join(s, fn) for s in sources if os.path.exists(os.path.join(s, fn))), fn)
                rel = os.path.relpath(full) if os.path.isabs(full) else full
                d = lines[(name, rel)]
                for ln in cls.iter("line"):
                    n = int(ln.get("number")); h = int(ln.get("hits"))
                    d[n] = max(d.get(n, 0), h)
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("reports", nargs="+")
    ap.add_argument("--min", type=float, default=0)
    ap.add_argument("--worst", type=int, default=15)
    ap.add_argument("--markdown")
    a = ap.parse_args()
    paths = [p for r in a.reports for p in glob.glob(r, recursive=True)]
    if not paths:
        print("Нет отчётов покрытия", file=sys.stderr); return 2
    lines = load(paths)
    per_asm = defaultdict(lambda: [0, 0]); per_file = []
    for (asm, fn), d in lines.items():
        cov = sum(1 for h in d.values() if h > 0); tot = len(d)
        per_asm[asm][0] += cov; per_asm[asm][1] += tot
        per_file.append((cov / tot if tot else 1, cov, tot, asm, fn))
    cov = sum(v[0] for v in per_asm.values()); tot = sum(v[1] for v in per_asm.values())
    total = 100.0 * cov / max(tot, 1)
    out = ["| Сборка | Покрыто строк | Всего | % |", "|---|---:|---:|---:|"]
    for asm, (c, t) in sorted(per_asm.items()):
        out.append(f"| {asm} | {c} | {t} | {100.0 * c / max(t, 1):.1f} |")
    out.append(f"| **Всего** | {cov} | {tot} | **{total:.1f}** |")
    out += ["", f"Файлы с наименьшим покрытием (из {len(per_file)}):", "", "| Файл | % | Строк |", "|---|---:|---:|"]
    for r, c, t, asm, fn in sorted(per_file)[:a.worst]:
        out.append(f"| {fn} | {100 * r:.1f} | {t} |")
    text = "\n".join(out)
    print(text)
    if a.markdown:
        with open(a.markdown, "a", encoding="utf-8") as f:
            f.write("## Покрытие кода тестами\n\n" + text + "\n")
    if total < a.min:
        print(f"Покрытие {total:.1f} % ниже порога {a.min} %", file=sys.stderr); return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
