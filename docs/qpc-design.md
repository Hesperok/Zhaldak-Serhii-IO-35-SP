# Архітектура LuxDose на QP/C v8.1.6 поверх FreeRTOS V11.1.0 (ЛР5)

## 1. Базові лінії та інтеграція QP/C

- **Базові версії (той самий репозиторій, той самий день вимірів):**
  - `lab3` (super loop, ELF `78ea2904eb00`): Flash `17 128 Б`, RAM `2 912 Б`.
  - `lab4` (FreeRTOS V11.1.0, ELF `f627c2d7408b`): Flash `27 368 Б`, RAM `10 224 Б` (`heap_4` `7 168 Б`).
  - `lab5` (QP/C v8.1.6 поверх FreeRTOS V11.1.0, ELF `802844d6d559`): Flash `31 572 Б` (96,35 %), RAM `10 048 Б` (81,77 %, 100 % статична алокація).
- **Прив’язка версій і ліцензій:** FreeRTOS-Kernel V11.1.0 (MIT), QP/C v8.1.6 (порт `freertos`, Quantum Leaps, GPLv3 для відкритого навчального проєкту).
- **Ключові зміни конфігурації ОС:** `configSUPPORT_STATIC_ALLOCATION = 1`, `configSUPPORT_DYNAMIC_ALLOCATION = 0`, `configUSE_MUTEXES = 0` (вмикається лише в окремій діагностичній цілі `-DQP_DIAG_MUTEX=1`), `configUSE_TICK_HOOK = 1` викликає `QTIMEEVT_TICK_FROM_ISR(0U)`.
- **Відповідність §4.4:** у `firmware/app/` повністю відсутні примітиви синхронізації FreeRTOS і блокувальні очікування (`xSemaphore`, `xQueue`, `vTaskDelay`, `TaskNotify`, `EventGroup`, `xTimer`, `HAL_Delay` — 0 збігів).

## 2. Активні об’єкти, пріоритети та пули подій

| АО | Пріор. | Черга | Стек (Б) | HWM S3 (Б) | Стани | Роль та володіння ресурсами |
|---|---|---|---|---|---|---|
| `AO_Sensor` | 6 | 6 | 464 | 148 | `measuring`, `waiting_bmp`, `fault` | 20-мс `QTimeEvt` LDR + публікація `SAMPLE_READY`, 1-с асинхронний запит BMP180 через `AO_Bus`. |
| `AO_Controller` | 5 | 8 | 496 | 188 | HSM `ready -> {idle, active, paused, debouncing}` | Власник `LuxApp`, 20-мс `QTimeEvt` дебаунсу кнопки (`EXTI0_1_IRQ -> POST_FROM_ISR`), LD4, безпечно ігнорує пізні `EXP_DONE`. |
| `AO_Console` | 4 | 16 | 592 | 184 | `ready` | Єдиний власник `USART2 TX` і парсер рядків `LINE_SIG` від `USART2_IRQ`. |
| `AO_Bus` | 3 | 6 | 480 | 136 | `serving`, `fault` | Єдиний власник I²C (BMP180) та SPI1 (microSD) без м’ютексів; fail-fast і автовідновлення за 100 мс. |
| `AO_Logger` | 2 | 6 (+`deferQ[4]`) | 432 | 188 | `idle`, `writing` | Чергує `LOG_CARD` через `QActive_defer/recall` і делегує коміт `AO_Bus`. |
| `AO_Export` | 1 | 6 | 432 | 160 | `idle`, `streaming` | 32 короткі RTC-кроки (`EXP_CHUNK_SIG` self-post) із таймером `EXP_TIMEOUT_SIG`. |

- **Статичні пули подій:** Pool 1 (`SampleEvt`/`BusDoneEvt`, 16 блоків, мін. вільно в S3 — `14/16`), Pool 2 (`BusReqEvt`/`ReplyEvt`/`LineEvt`/`LogCardEvt`, 20 блоків, мін. вільно — `15/20`), Pool 3 (`ExpStartEvt`, 6 блоків, мін. вільно — `3/6`).
