#pragma once
#include "optics.h"
#include "sd_spi.h"

int stand_init(void);
int adc_read(uint16_t *out);
int bmp_bus(bool write, uint8_t reg, uint8_t *data, unsigned size);
bool key_down(void);
SpiLink stand_spi_link(void);
void probe_event(bool high);
void probe_store(bool high);
void led_set(bool on);

/* Microsecond timer (TIM3 1 MHz free-running) */
void perf_timer_init(void);
uint32_t perf_us(void);
uint64_t perf_us64(void);

/* Interrupt-driven UART RX ring & button edge timestamp */
void stand_irq_init(void);
void stand_set_isr_hooks(void (*on_btn)(uint32_t edge_us),
                         void (*on_rx)(uint8_t byte, uint32_t now_us));
void stand_set_prio_pins(uint8_t prio);
bool uart_rx_pop(uint8_t *out);
uint32_t uart_rx_ore_count(void);
uint32_t uart_rx_drop_count(void);
uint32_t uart_last_eol_us(void);
void uart_reset_err_counts(void);

bool btn_irq_take(uint32_t *edge_us);
uint32_t btn_irq_edge_us(void);

/* Stack painting (main stack MSP) */
void stack_paint(void);
uint32_t stack_used_bytes(void);
uint32_t stack_total_bytes(void);
