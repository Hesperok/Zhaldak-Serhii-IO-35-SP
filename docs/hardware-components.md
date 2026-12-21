# Канали LuxDose

| Канал | Підключення та режим | Обґрунтування |
|---|---|---|
| Температура | BMP180, 3,3 В, GND, PB8 SCL та PB9 SDA, open-drain GPIO (~33,8 кГц, у межах ≤100 кГц). Адреса `0x77`, ID `0xD0 → 0x55`. Коефіцієнти `AC5, AC6, MC, MD` з EEPROM `0xAA..0xBF`. Команда `0x2E` у `0xF4`, через ≥4,5 мс читання `UT` з `0xF6–F7`. | [Bosch BST-BMP180-DS000-09](https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf), с. 6–7, 14–15, 18–22. [Модель](https://docs.wokwi.com/parts/board-bmp180). |
| Світло | Вихід `AO` подільника LDR і 10 кОм на `PA0` (`ADC1_IN0`), 3,3 В, 12 біт (0…4095), медіана трьох відліків, переведення у `0…1000 ‰`. | [Схема Wokwi](https://docs.wokwi.com/parts/wokwi-photoresistor-sensor). Максимальний струм аналогової гілки ≤ 0,33 мА. |
| Межа зразка | Кнопка між `PA1` і `GND`, внутрішній pull-up (замкнено = 0), програмне пригнічення брязкоту 20 мс. | [Контакти і брязкіт](https://docs.wokwi.com/parts/wokwi-pushbutton). |
| Незалежна пам’ять | microSD (`wokwi-microsd-card`) на `SPI1`: `PB3` SCK, `PB4` MISO (`DO`), `PB5` MOSI (`DI`), `PA4` програмний `CS#`. Mode 0, 375 кГц init / 3 МГц робочий. Двослотовий журнал у секторах `LBA 2048` і `2049` з CRC-32. | SD Physical Layer Spec Part 1 §7; [Модель Wokwi](https://docs.wokwi.com/parts/wokwi-microsd-card). Зберігає 32 КБ внутрішньої Flash під RTOS/QP/C і дає відтворюване відновлення після обриву запису. |
| Контроль | `PA2` TX, `PA3` RX (AF1, USART2 115200 8N1); `PA5` LD4 (активний високий); `PB0/PB1/PB2` службові маркери `ADC/EVENT/STORE`. | [Nucleo-C031C6](https://docs.wokwi.com/parts/board-st-nucleo-c031c6), [STM32C031C6 DS13867](https://www.st.com/resource/en/datasheet/stm32c031c6.pdf). |
