# LuxDose

Жалдак Сергій Денисович, ІО-35

Реєстратор відносної світлової експозиції зразків на Nucleo-C031C6. Проєкт використовує STM32 HAL і C для Cortex-M0+.

З кореня виконайте `make build` з увімкненим Docker. Ціль `make clean` видаляє тільки каталог firmware/build. Для запуску відкрийте корінь у VS Code та виконайте Wokwi: Start Simulator. Завантажується firmware/build/firmware.hex, символи беруться з однойменного ELF. Після зміни прошивки зупиніть і запустіть симуляцію заново.

Основа — SP-Boilerplate на базі [прикладу Wokwi](https://github.com/wokwi/stm32-hello-wokwi). Збережено проєкт CubeMX, стартовий код, драйвери ST, CMSIS та їхні ліцензії.
