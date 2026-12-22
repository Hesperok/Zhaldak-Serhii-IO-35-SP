#include "fmt.h"
#include "main.h"

void uart_putc(char c) {
  while ((USART2->ISR & USART_ISR_TXE_TXFNF) == 0u) {
  }
  USART2->TDR = (uint8_t)c;
}

void uart_puts(const char *s) {
  while (*s)
    uart_putc(*s++);
}

static void put_uint(uint32_t v, unsigned base, unsigned width, char pad) {
  char buf[12];
  unsigned n = 0u;
  if (v == 0u) {
    buf[n++] = '0';
  } else {
    while (v > 0u) {
      uint32_t d = v % base;
      buf[n++] = (char)(d < 10u ? ('0' + d) : ('a' + (d - 10u)));
      v /= base;
    }
  }
  while (n < width)
    uart_putc(pad), width--;
  while (n > 0u)
    uart_putc(buf[--n]);
}

void uart_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  for (; *fmt; fmt++) {
    if (*fmt != '%') {
      uart_putc(*fmt);
      continue;
    }
    fmt++;
    char pad = ' ';
    unsigned width = 0u;
    if (*fmt == '0') {
      pad = '0';
      fmt++;
    }
    while (*fmt >= '0' && *fmt <= '9') {
      width = width * 10u + (unsigned)(*fmt - '0');
      fmt++;
    }
    if (*fmt == 'l')
      fmt++;
    switch (*fmt) {
    case 's': {
      const char *s = va_arg(ap, const char *);
      uart_puts(s ? s : "(null)");
      break;
    }
    case 'u':
      put_uint(va_arg(ap, unsigned int), 10u, width, pad);
      break;
    case 'd': {
      int32_t v = va_arg(ap, int32_t);
      if (v < 0) {
        uart_putc('-');
        put_uint((uint32_t)(-(int64_t)v), 10u, width > 0 ? width - 1u : 0u, pad);
      } else {
        put_uint((uint32_t)v, 10u, width, pad);
      }
      break;
    }
    case 'x':
      put_uint(va_arg(ap, unsigned int), 16u, width, pad);
      break;
    case '%':
      uart_putc('%');
      break;
    default:
      break;
    }
  }
  va_end(ap);
}
