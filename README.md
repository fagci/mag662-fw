# mag662-fw

Прошивка и заметки по радио **HamGeek MAG662 / S-radio 662** на STM32L051C8T6.

## Что внутри

- `src/` — исходники прошивок и драйверов:
  - `bootloader.c/h` — программный переход в системный ROM-загрузчик STM32L051 (`0x1FF00000`).
  - `main.c` — минимальная jumper-прошивка (при сбросе уходит в загрузчик).
  - `shell_main.c` — UART-шелл для диагностики (`pins`, `spi`, `i2c`, `disp`, `demo`, `contrast`, `set`, `boot`, ...).
  - `diag_main.c`, `display_main.c`, `backlight_main.c` — ранние диагностические прошивки.
  - `driver/st7565.c/h` — драйвер ST7565/ST7567 (адаптирован под STM32L051).
  - `ui/graphics.c/h`, `ui/fonts/*` — графика и шрифты, портированы из `../k10-k1-fw`.
- `firmware.ld` — линкер-скрипт (64 КБ Flash, 8 КБ RAM).
- `Makefile` — сборка `mag662-shell`, `mag662-jumper` и др.
- `external/cmsis-core`, `external/cmsis-device-l0` — CMSIS Core и device-заголовки STM32L0.
- `hardware.md` — заметки по железу и распиновке.
- `PROGRESS.md` — подробный журнал прогресса, найденные пины, команды, текущие гипотезы и следующие шаги.
- `DS_stm32l051c6.pdf` — даташит MCU.

## Сборка

```bash
# jumper-прошивка (минимальный переход в загрузчик)
make

# диагностический UART-шелл
make TARGET=bin/mag662-shell BUILD_DIR=obj-shell MAIN=src/shell_main.c all
```

Ключевые флаги: `-DSTM32L051xx -mcpu=cortex-m0plus -mthumb -mfloat-abi=soft`.

## Прошивка

Через UART-загрузчик STM32 (USART1 PA9/PA10, 8E1, 115200) и ESP32-C3 мост:

```bash
# при необходимости сбросить/поднять BOOT0=3.3В и передёрнуть питание
stm32flash -b 115200 -w bin/mag662-shell.bin -v -g 0x08000000 /dev/ttyACM0
```

Если ESP32-C3 мост перестал отвечать, его можно перезапустить:

```bash
esptool.py --chip esp32c3 --port /dev/ttyACM0 --before default_reset --after hard_reset chip_id
```

## Текущее состояние (кратко)

- RDP Level 1 снят (`stm32flash -k`), стоковая прошивка стёрта.
- Системный загрузчик: `0x1FF00000`.
- TEF6686: `I2C1` (`PB6/PB7`), адрес `0x64`.
- Подсветка дисплея: `PA3` (`1` = вкл).
- Дисплей ST7565/ST7567: команды доходят (контраст меняется), но чистый вывод в GDDRAM пока не получен — см. `PROGRESS.md`.
- Библиотека графики/шрифтов из `k10-fw` портирована, команда `demo` рисует рамку и текст, но на текущем железе это ещё требует отладки пина DC/CS.

## Полезные команды шелла

После запуска `mag662-shell` по UART (115200 8E1):

- `help`
- `pins` — скан GPIO pull-up/pull-down
- `spi` — скан SPI1/SPI2
- `i2c` — скан I2C1/I2C2
- `disp [0..9]` — перебор вариантов CS/DC/RST
- `demo` — тестовая отрисовка (рамка + текст)
- `contrast <0..15>` — установка контраста
- `set <pin> <0|1|z>` — управление пином (например `set PA3 1`)
- `boot` — переход в ROM-загрузчик

## Ссылки

- https://github.com/STMicroelectronics/cmsis-core
- https://github.com/STMicroelectronics/cmsis-device-l0
- https://github.com/PE5PVB/TEF6686_ESP32
- https://github.com/fagci/mag662-fw
