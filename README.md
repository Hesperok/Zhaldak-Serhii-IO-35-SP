# LuxDose

Жалдак Сергій Денисович, ІО-35

Реєстратор відносної світлової експозиції зразків на Nucleo-C031C6 (STM32C031C6, Cortex-M0+, 48 МГц).

## Команди

- `make build` — збірка прошивки ARM GCC 10.3.1 у Docker (потрібен увімкнений Docker).
- `make test` — перевірка правила шарових залежностей (`check-deps`) і запуск хостових тестів.
- `make coverage` — запуск хостових тестів із підрахунком покриття (`gcov` / `llvm-cov`).
- `make clean` — очищення `firmware/build` та `tests/build`.

## Запуск у Wokwi

Створіть початковий образ карти `truncate -s 8M journal.img`, відкрийте корінь репозиторію у VS Code та виконайте `Wokwi: Start Simulator`. Завантажується `firmware/build/firmware.hex`, символи беруться з `firmware/build/firmware.elf`.

## Структура

- `firmware/Core/` — код ініціалізації STM32CubeMX.
- `firmware/Drivers/` — STM32C0 HAL v1.0.1 і CMSIS (вендорський код).
- `firmware/board/` — адаптація до плати (`stand.c/.h`).
- `firmware/sensors/` — незалежні драйвери BMP180, LDR/кнопки (`optics.c`) і microSD SPI (`sd_spi.c`).
- `firmware/app/` — бізнес-логіка та двослотовий журнал із CRC-32 (`card_store.c`).
- `tests/` — хостові тести з test doubles і векторами з логічного аналізатора.
- `docs/` — PRD, pinout, архітектура, записи аналізатора й звіти.

Основа — SP-Boilerplate на базі [прикладу Wokwi](https://github.com/wokwi/stm32-hello-wokwi). Збережено проєкт CubeMX, драйвери ST, CMSIS та їхні ліцензії.

## Залежності та ліцензії (ЛР4–ЛР5)
- **FreeRTOS-Kernel V11.1.0** (`firmware/Middlewares/FreeRTOS/`, порт `GCC/ARM_CM0`, `configSUPPORT_STATIC_ALLOCATION=1`) — ліцензія MIT.
- **QP/C v8.1.6** (`firmware/Middlewares/qpc/`, порт `freertos`, Quantum Leaps) — подвійна ліцензія GPLv3 / комерційна (`firmware/Middlewares/qpc/LICENSES/GPL-3.0-or-later.txt`), використовується в межах відкритого навчального проєкту на умовах GPLv3.
