#!/bin/bash
# Установка Aero2D из архива .zip: копирование в «Программы», снятие карантина, подпись ad-hoc на этом компьютере.
# Запуск в Терминале (путь — к распакованной папке):  bash ~/Downloads/Aero2D-<версия>-osx-arm64/install.sh
set -euo pipefail
cd "$(dirname "$0")"
if [ ! -d Aero2D.app ]; then echo "Рядом с install.sh нет Aero2D.app — распакуйте архив целиком."; exit 1; fi
DEST=/Applications
if [ ! -w "$DEST" ]; then DEST="$HOME/Applications"; mkdir -p "$DEST"; fi
echo "Копирование в $DEST…"
rm -rf "$DEST/Aero2D.app"
cp -R Aero2D.app "$DEST/"
# Браузер помечает скачанные файлы «карантином», и Gatekeeper не открывает приложение без подписи разработчика
xattr -cr "$DEST/Aero2D.app"
# Подпись ad-hoc (без сертификата): на Apple Silicon программа без подписи не запускается
codesign --force --deep --sign - "$DEST/Aero2D.app"
# Пакетный режим в Терминале: aero2d-batch
if [ -d /usr/local/bin ] && [ -w /usr/local/bin ]; then
  ln -sf "$DEST/Aero2D.app/Contents/MacOS/aero2d-batch" /usr/local/bin/aero2d-batch
  echo "Пакетный режим: aero2d-batch"
else
  echo "Пакетный режим: $DEST/Aero2D.app/Contents/MacOS/aero2d-batch"
fi
echo "Готово: $DEST/Aero2D.app"
open "$DEST/Aero2D.app" || true
