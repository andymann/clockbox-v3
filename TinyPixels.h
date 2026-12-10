/*
  TinyPixels — minimal WS2812 (NeoPixel) driver for ClockBox v3.

  Drop-in replacement for the subset of Adafruit_NeoPixel the sketch uses
  (begin, setPixelColor, Color, clear, show), without heap allocation or
  runtime pin lookup.

  Fixed configuration:
    - ATmega32U4 @ 16 MHz
    - Data pin: Arduino D10 = PB6
    - GRB colour order, 800 kHz
*/
#pragma once
#include <Arduino.h>

#if F_CPU != 16000000UL
#error "TinyPixels timing is written for 16 MHz"
#endif

#define TINYPIXELS_PORT PORTB
#define TINYPIXELS_DDR  DDRB
#define TINYPIXELS_BIT  6   // D10 on Leonardo / ATmega32U4

template <uint8_t N>
class TinyPixels {
public:
  void begin() {
    TINYPIXELS_DDR |= _BV(TINYPIXELS_BIT);
    TINYPIXELS_PORT &= ~_BV(TINYPIXELS_BIT);
  }

  static uint32_t Color(uint8_t r, uint8_t g, uint8_t b) {
    return ((uint32_t)r << 16) | ((uint16_t)g << 8) | b;
  }

  void setPixelColor(uint8_t n, uint32_t c) {
    if (n >= N) return;
    uint8_t *p = &buf[n * 3];
    p[0] = (uint8_t)(c >> 8);   // G
    p[1] = (uint8_t)(c >> 16);  // R
    p[2] = (uint8_t)c;          // B
  }

  void clear() { memset(buf, 0, sizeof(buf)); }

  void show() {
    // Newer WS2812B parts need >= 280 us low between frames to latch (older
    // ones 50 us). Too short a gap lets later LEDs in the chain latch while
    // earlier ones still forward data, which lights up the last LED.
    while ((uint32_t)(micros() - lastShow) < 300) {}

    uint8_t sreg = SREG;
    cli();
    // Read the port only with interrupts off, so an ISR changing other PORTB
    // pins (e.g. the mux select lines) can't be overwritten with stale values.
    uint8_t hi = TINYPIXELS_PORT | _BV(TINYPIXELS_BIT);
    uint8_t lo = TINYPIXELS_PORT & ~_BV(TINYPIXELS_BIT);
    for (uint8_t i = 0; i < sizeof(buf); i++) {
      uint8_t b = buf[i];
      uint8_t ctr;
      // 20 cycles/bit = 1.25 us. '0': 6 cycles high (375 ns), '1': 12 cycles high (750 ns).
      asm volatile(
        "ldi  %0, 8        \n\t"
        "1:                \n\t"
        "out  %2, %3       \n\t"  // high
        "nop \n\t nop \n\t nop \n\t nop \n\t"
        "sbrs %1, 7        \n\t"
        "out  %2, %4       \n\t"  // low here if bit is 0
        "lsl  %1           \n\t"
        "nop \n\t nop \n\t nop \n\t nop \n\t"
        "out  %2, %4       \n\t"  // low here if bit is 1
        "nop \n\t nop \n\t nop \n\t nop \n\t"
        "dec  %0           \n\t"
        "brne 1b           \n\t"
        : "=&d"(ctr), "+r"(b)
        : "I"(_SFR_IO_ADDR(TINYPIXELS_PORT)), "r"(hi), "r"(lo));
    }
    SREG = sreg;
    lastShow = micros();
  }

private:
  uint8_t buf[N * 3] = {0};
  volatile uint32_t lastShow = 0;  // written from ISR and main loop
};
