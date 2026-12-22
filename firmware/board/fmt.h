#pragma once
#include <stdarg.h>
#include <stdint.h>

void uart_putc(char c);
void uart_puts(const char *s);
void uart_printf(const char *fmt, ...);
