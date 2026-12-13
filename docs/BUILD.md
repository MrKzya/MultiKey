# Сборка MultiKey

Точка входа — [src.ino](../src/src.ino). Целевая плата — классическая Arduino Nano с ATmega328P, 16 МГц. История проекта и измерения описаны в [OPTIMIZATION.md](OPTIMIZATION.md).

## Версии для воспроизводимой сборки

| Компонент | Версия | Как устанавливается |
| --- | --- | --- |
| Arduino CLI | 1.2.2 | Отдельная программа, использованная для сравнения |
| Arduino AVR Boards (`arduino:avr`) | 1.8.6 | Boards Manager или `arduino-cli core install` |
| AVR-GCC | 7.3.0, пакет `7.3.0-atmel3.6.1-arduino7` | Вместе с AVR Core |
| avr-libc, в том числе `avr/pgmspace.h` | 2.0.0 | Вместе с AVR-GCC |
| U8g2 | 2.36.12 | Library Manager |
| OneWire | 2.3.8 | Library Manager |
| OneWireHub, в том числе `DS2401.h` | 1.2.0 | Library Manager |
| Wire, EEPROM, SPI | Wire 1.0, EEPROM 2.0, SPI 1.0 | В составе AVR Core. SPI обнаруживается через U8g2 |

OneWireHub 1.2.0 указан в оригинальном README и отдельном скетче. Остальные версии зафиксированы по успешно собранным версиям прошивки. История проекта содержит имена библиотек, но не фиксирует их исходные версии. [OneWireHub 1.2.0](https://github.com/orgua/OneWireHub/releases/tag/1.2.0) · [U8g2](https://github.com/olikraus/U8g2_Arduino/releases) · [OneWire](https://github.com/PaulStoffregen/OneWire/releases)

## macOS Intel

Скачайте `arduino-cli_1.2.2_macOS_64bit.tar.gz` из релиза Arduino CLI, распакуйте `arduino-cli` и добавьте папку с бинарником в `PATH`. Нужен архив для `x86_64`. [Релиз Arduino CLI 1.2.2](https://github.com/arduino/arduino-cli/releases/tag/v1.2.2)

```sh
tool_dir="$(mktemp -d "${TMPDIR:-/tmp}/multikey-cli.XXXXXX")"
curl -fL 'https://downloads.arduino.cc/arduino-cli/arduino-cli_1.2.2_macOS_64bit.tar.gz' \
  -o "$tool_dir/arduino-cli.tar.gz"
tar -xzf "$tool_dir/arduino-cli.tar.gz" -C "$tool_dir" arduino-cli
export PATH="$tool_dir:$PATH"
arduino-cli version
```

## NixOS

Запустите оболочку с `arduino-cli` из nixpkgs. Пакет для Linux использует FHS-обёртку, в которой могут запускаться компилятор и вспомогательные программы, скачанные Arduino CLI. Версию CLI задаёт ревизия nixpkgs. Версии AVR Core и библиотек определяют команды в следующем разделе. [Пакет arduino-cli в nixpkgs](https://github.com/NixOS/nixpkgs/blob/master/pkgs/by-name/ar/arduino-cli/package.nix)

```sh
nix --extra-experimental-features 'nix-command flakes' shell nixpkgs#arduino-cli
arduino-cli version
```

При использовании настроенного канала доступна команда `nix-shell -p arduino-cli`.

## Установка зависимостей и сборка через CLI

Команды выполняются из корня репозитория в той же оболочке. Три переменные `ARDUINO_DIRECTORIES_*` изолируют установку от библиотек Arduino IDE. При повторной сборке используйте тот же каталог `arduino_env`.

```sh
arduino_env="$(mktemp -d "${TMPDIR:-/tmp}/multikey-build.XXXXXX")"
export ARDUINO_DIRECTORIES_DATA="$arduino_env/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$arduino_env/downloads"
export ARDUINO_DIRECTORIES_USER="$arduino_env/user"

arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.6
arduino-cli lib update-index
arduino-cli lib install U8g2@2.36.12 OneWire@2.3.8 OneWireHub@1.2.0

fqbn=arduino:avr:nano:cpu=atmega328
arduino-cli compile --fqbn "$fqbn" --warnings all \
  --build-path "$arduino_env/current" src
```

Для сравнения соберите исходную версию до рефакторинга и тег с теми же зависимостями и параметрами.

```sh
mkdir -p "$arduino_env/baseline/src"
git show 8e7ec96:src/src.ino > "$arduino_env/baseline/src/src.ino"
arduino-cli compile --fqbn "$fqbn" --warnings all \
  --build-path "$arduino_env/original" "$arduino_env/baseline/src"

mkdir -p "$arduino_env/tag/src"
git show v0.52:src/src.ino > "$arduino_env/tag/src/src.ino"
arduino-cli compile --fqbn "$fqbn" --warnings all \
  --build-path "$arduino_env/original-tag" "$arduino_env/tag/src"
```

Для Nano со старым загрузчиком используйте `arduino:avr:nano:cpu=atmega328old`. Обе настройки дают тот же HEX приложения при AVR Core 1.8.6. Параметры загрузчика и скорость загрузки различаются. [Конфигурация Arduino Nano в AVR Core 1.8.6](https://github.com/arduino/ArduinoCore-avr/blob/1.8.6/boards.txt)

## Arduino IDE 2

1. Установите **Arduino AVR Boards 1.8.6** через Boards Manager.
2. Установите **U8g2 2.36.12**, **OneWire 2.3.8** и **OneWireHub 1.2.0** через Library Manager.
3. Откройте `src/src.ino` прямо из папки `src/`. Выберите **Arduino Nano**, затем **ATmega328P** или **ATmega328P (Old Bootloader)** по загрузчику платы.
4. Нажмите **Verify**. Файлы `.cpp` рядом со скетчем включаются в сборку автоматически.

В аудите использовался Arduino CLI. Отдельный запуск Arduino IDE, сборка на NixOS и физическая проверка платы не проводились.

## Тесты навигации и кнопок

Достаточно компилятора C++11 для компьютера. На macOS подойдёт Clang из Command Line Tools, на NixOS — GCC из `nix-shell -p gcc`. Запуск из корня репозитория.

```sh
test_dir="$(mktemp -d "${TMPDIR:-/tmp}/multikey-test.XXXXXX")"
c++ -std=c++11 -Wall -Wextra -Werror -pedantic -Isrc \
  src/Navigation.cpp tests/navigation_test.cpp -o "$test_dir/navigation-test"
"$test_dir/navigation-test"
```
