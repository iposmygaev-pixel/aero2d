#!/usr/bin/env python3
"""Info.plist пакета Aero2D.app: значок и связь с файлами проектов *.a2d (без PlistBuddy — работает и на Linux).
Запуск: python3 build/mac-plist.py Aero2D.app/Contents/Info.plist"""
import plistlib
import sys

path = sys.argv[1]
raw = open(path, "rb").read()
if raw.startswith(b"\xef\xbb\xbf"):  # Dotnet.Bundle пишет UTF-8 с BOM
    raw = raw[3:]
plist = plistlib.loads(raw)
plist["CFBundleIconFile"] = "Aero2D.icns"
plist["CFBundleDocumentTypes"] = [{
    "CFBundleTypeName": "Проект Aero2D",
    "CFBundleTypeRole": "Editor",
    "CFBundleTypeIconFile": "Aero2D.icns",
    "CFBundleTypeExtensions": ["a2d"],
}]
with open(path, "wb") as f:
    plistlib.dump(plist, f)
print("Info.plist: значок и тип файлов .a2d")
