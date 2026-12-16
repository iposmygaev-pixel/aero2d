#!/usr/bin/env python3
"""Проверка подписи исполняемых файлов macOS (Mach-O) без macOS.

Для каждого файла Mach-O (в том числе внутри пакета .app и в универсальных «fat»-файлах) ищется команда
загрузки LC_CODE_SIGNATURE, разбирается SuperBlob подписи, и для каждого CodeDirectory пересчитываются хэши
страниц кода. На Apple Silicon ядро не запускает код arm64 без действительной подписи (хотя бы ad-hoc), поэтому
пакет, собранный на Linux, проверяется здесь до упаковки в архив.

Запуск:
  python3 build/macho-check.py [--require-signed] ПУТЬ...   (файл или каталог, например Aero2D.app)
  python3 build/macho-check.py --self-test
Код возврата 1 — подпись повреждена (хэш страницы не совпал) или, с --require-signed, есть файл без подписи.
"""
import hashlib
import os
import struct
import sys

LC_CODE_SIGNATURE = 0x1D
MH_MAGIC_64 = 0xFEEDFACF
FAT_MAGIC, FAT_MAGIC_64 = 0xCAFEBABE, 0xCAFEBABF
CSMAGIC_EMBEDDED_SIGNATURE = 0xFADE0CC0
CSMAGIC_CODEDIRECTORY = 0xFADE0C02
CS_ADHOC, CS_LINKER_SIGNED = 0x2, 0x20000
HASHES = {1: ("sha1", 20), 2: ("sha256", 32), 3: ("sha256", 20), 4: ("sha384", 48)}
CPU = {0x7: "x86", 0x1000007: "x86_64", 0xC: "arm", 0x100000C: "arm64"}


class BadSignature(Exception):
    pass


def slices(data):
    """(смещение, длина) каждого среза: тонкий файл — один срез, «fat» — по одному на архитектуру."""
    if len(data) < 8:
        return []
    magic_be = struct.unpack_from(">I", data, 0)[0]
    if magic_be in (FAT_MAGIC, FAT_MAGIC_64):
        n = struct.unpack_from(">I", data, 4)[0]
        if n > 64:  # байт-код Java тоже начинается с CAFEBABE
            return []
        out, off = [], 8
        for _ in range(n):
            if magic_be == FAT_MAGIC:
                _, _, o, size, _ = struct.unpack_from(">iiIII", data, off)
                off += 20
            else:
                _, _, o, size, _, _ = struct.unpack_from(">iiQQII", data, off)
                off += 32
            out.append((o, size))
        return out
    if struct.unpack_from("<I", data, 0)[0] == MH_MAGIC_64:
        return [(0, len(data))]
    return []


def check_slice(d):
    """Сведения о срезе: архитектура, тип файла, подпись. Исключение BadSignature — хэш не совпал."""
    cputype, _, filetype, ncmds, _, _, _ = struct.unpack_from("<iiIIIII", d, 4)
    arch = CPU.get(cputype & 0xFFFFFFFF, hex(cputype & 0xFFFFFFFF))
    off, sig = 32, None
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", d, off)
        if cmd == LC_CODE_SIGNATURE:
            sig = struct.unpack_from("<II", d, off + 8)
        off += size
    if sig is None:
        return arch, filetype, None
    dataoff, datasize = sig
    if dataoff + datasize > len(d):
        raise BadSignature("подпись выходит за конец файла")
    magic, _, count = struct.unpack_from(">III", d, dataoff)
    if magic != CSMAGIC_EMBEDDED_SIGNATURE:
        raise BadSignature("нет SuperBlob подписи (magic %08x)" % magic)
    kinds, checked = [], 0
    for i in range(count):
        btype, boff = struct.unpack_from(">II", d, dataoff + 12 + 8 * i)
        if btype != 0 and not 0x1000 <= btype < 0x1010:
            continue
        cd = dataoff + boff
        (cmagic, _, version, flags, hash_off, _, _, n_code, code_limit, hash_size, hash_type, _, page_log) = \
            struct.unpack_from(">IIIIIIIIIBBBB", d, cd)
        if cmagic != CSMAGIC_CODEDIRECTORY:
            raise BadSignature("неверный CodeDirectory")
        if hash_type not in HASHES or HASHES[hash_type][1] != hash_size:
            raise BadSignature("неизвестный тип хэша %d" % hash_type)
        if code_limit > dataoff:
            raise BadSignature("подписанная область заходит на саму подпись")
        page = 1 << page_log if page_log else code_limit
        if n_code != (code_limit + page - 1) // page:
            raise BadSignature("число страниц не соответствует codeLimit")
        name = HASHES[hash_type][0]
        for p in range(n_code):
            chunk = d[p * page:min((p + 1) * page, code_limit)]
            want = d[cd + hash_off + p * hash_size: cd + hash_off + (p + 1) * hash_size]
            if hashlib.new(name, chunk).digest()[:hash_size] != want:
                raise BadSignature("хэш страницы %d не совпадает" % p)
        checked += n_code
        kind = []
        if flags & CS_ADHOC:
            kind.append("ad-hoc")
        if flags & CS_LINKER_SIGNED:
            kind.append("линковщик")
        kinds.append("%s %s, %d стр." % ("/".join(kind) or "сертификат", name, n_code))
    if not kinds:
        raise BadSignature("в подписи нет CodeDirectory")
    return arch, filetype, "; ".join(kinds)


def check_file(path):
    """Список (архитектура, тип, подпись или None) по срезам; пустой — не Mach-O."""
    with open(path, "rb") as f:
        data = f.read()
    return [check_slice(data[o:o + n]) for o, n in slices(data)]


def walk(paths):
    for p in paths:
        if os.path.isdir(p):
            for root, _, files in os.walk(p):
                for fn in sorted(files):
                    full = os.path.join(root, fn)
                    if not os.path.islink(full):
                        yield full
        else:
            yield p


def main(argv):
    require = "--require-signed" in argv
    paths = [a for a in argv if not a.startswith("--")]
    bad = unsigned = total = 0
    for path in walk(paths):
        try:
            info = check_file(path)
        except BadSignature as e:
            print("ПОВРЕЖДЕНА  %s: %s" % (path, e))
            bad += 1
            continue
        except (struct.error, OSError):
            continue
        for arch, ftype, sig in info:
            total += 1
            kind = {2: "программа", 6: "библиотека", 8: "модуль"}.get(ftype, "тип %d" % ftype)
            if sig is None:
                unsigned += 1
                print("БЕЗ ПОДПИСИ %s [%s, %s]" % (path, arch, kind))
            else:
                print("подписан    %s [%s, %s]: %s" % (path, arch, kind, sig))
    print("Файлов Mach-O (срезов): %d, без подписи: %d, с повреждённой подписью: %d" % (total, unsigned, bad))
    return 1 if bad or (require and unsigned) else 0


def self_test():
    """Синтетический файл Mach-O с подписью ad-hoc: целый проходит, изменённый байт кода — ошибка, без подписи — «без подписи»."""
    import tempfile
    page = 4096
    code = bytearray(3 * page + 100)
    struct.pack_into("<IiiIIIII", code, 0, MH_MAGIC_64, 0x100000C, 0, 2, 1, 16, 0, 0)
    for i in range(48, len(code)):
        code[i] = (i * 7) & 0xFF
    sig_off = len(code)
    struct.pack_into("<IIII", code, 32, LC_CODE_SIGNATURE, 16, sig_off, 0)
    n = (sig_off + page - 1) // page
    ident = b"test\0"
    hdr = 44
    struct.pack_into("<I", code, 44, 20 + hdr + len(ident) + 32 * n)  # размер подписи — до хэшей: он внутри страницы 0
    hashes = b"".join(hashlib.sha256(bytes(code[p * page:min((p + 1) * page, sig_off)])).digest() for p in range(n))
    cd = struct.pack(">IIIIIIIIIBBBBI", CSMAGIC_CODEDIRECTORY, hdr + len(ident) + len(hashes), 0x20001, CS_ADHOC,
                     hdr + len(ident), hdr, 0, n, sig_off, 32, 2, 0, 12, 0)
    cd += ident + hashes
    blob = struct.pack(">IIIII", CSMAGIC_EMBEDDED_SIGNATURE, 20 + len(cd), 1, 0, 20) + cd
    assert struct.unpack_from("<I", code, 44)[0] == len(blob)
    good = bytes(code) + blob
    with tempfile.TemporaryDirectory() as tmp:
        p = os.path.join(tmp, "good")
        open(p, "wb").write(good)
        info = check_file(p)
        assert info and info[0][0] == "arm64" and info[0][2].startswith("ad-hoc"), info
        assert main([p, "--require-signed"]) == 0
        broken = bytearray(good)
        broken[page + 5] ^= 1
        open(p, "wb").write(broken)
        try:
            check_file(p)
            raise AssertionError("изменённый код не обнаружен")
        except BadSignature:
            pass
        assert main([p]) == 1
        plain = bytearray(code)
        struct.pack_into("<II", plain, 32, 0x2, 16)  # LC_SYMTAB вместо подписи
        open(p, "wb").write(plain)
        assert check_file(p)[0][2] is None
        assert main([p]) == 0 and main([p, "--require-signed"]) == 1
        fat = struct.pack(">IIiiIII", FAT_MAGIC, 1, 0x100000C, 0, page, len(good), 12)
        fat += b"\0" * (page - len(fat)) + good
        open(p, "wb").write(fat)
        assert check_file(p)[0][2].startswith("ad-hoc")
        open(p, "wb").write(b"#!/bin/sh\necho\n")
        assert check_file(p) == []
    print("Самопроверка пройдена")
    return 0


if __name__ == "__main__":
    if "--self-test" in sys.argv[1:]:
        sys.exit(self_test())
    sys.exit(main(sys.argv[1:]))
