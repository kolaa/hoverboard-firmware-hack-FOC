/*
 * B0 / A01 (static model): compute the ADC clock from the real configuration
 * files and reject anything above 14 MHz.
 *
 * The model reads the active ADC prescaler from Src/main.c, the divider used
 * by the timing math from Inc/config.h, and the PLL multiplier from
 * Src/main.c (HSI/2 * PLLMUL). It does not trust a copy of the numbers.
 *
 * On the current firmware the active prescaler is /4 at 64 MHz = 16 MHz, so
 * this test FAILS. It is meant to fail until the ADC clock is fixed (B5).
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define ADC_CLOCK_MAX_HZ 14000000u   /* ST DS5792 and GD32F103xx Rev 3.3 */
#define HSI_HZ           8000000u

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static int read_text(const char *dir, const char *name, char *buf, size_t len) {
  char path[1024];
  snprintf(path, sizeof(path), "%s/%s", dir, name);
  FILE *f = fopen(path, "rb");
  if (!f) { printf("cannot open %s\n", path); return 0; }
  size_t n = fread(buf, 1, len - 1, f);
  buf[n] = 0;
  fclose(f);
  return 1;
}

/* Last active (= not commented out) ADC prescaler in main.c.
 * Returns the divider (4, 6, 8) or 0 if none was found. */
static int parse_adc_prescaler(const char *text) {
  int div = 0;
  const char *p = text;
  while ((p = strstr(p, "AdcClockSelection")) != NULL) {
    /* Is the line commented out? Look back to the start of the line. */
    const char *line = p;
    while (line > text && line[-1] != '\n') line--;
    int commented = 0;
    for (const char *q = line; q < p; q++) {
      if (q[0] == '/' && q[1] == '/') { commented = 1; break; }
    }
    const char *d = strstr(p, "RCC_ADCPCLK2_DIV");
    if (d && d < p + 120) {
      int n = atoi(d + strlen("RCC_ADCPCLK2_DIV"));
      if (!commented && n > 0) div = n;   /* keep the last active value */
    }
    p += strlen("AdcClockSelection");
  }
  return div;
}

/* #define ADC_CLOCK_DIV (n) in config.h */
static int parse_config_div(const char *text) {
  const char *p = strstr(text, "#define ADC_CLOCK_DIV");
  if (!p) return 0;
  p = strchr(p, '(');
  return p ? atoi(p + 1) : 0;
}

/* PLLMUL from main.c: RCC_PLL_MUL16 -> 16 */
static int parse_pll_mul(const char *text) {
  const char *p = strstr(text, "RCC_PLL_MUL");
  if (!p) return 0;
  return atoi(p + strlen("RCC_PLL_MUL"));
}

static unsigned adc_hz(unsigned sysclk, int div) { return div ? sysclk / div : 0; }

int main(int argc, char **argv) {
  const char *root = argc > 1 ? argv[1] : ".";
  static char main_c[60000], config_h[60000];
  if (!read_text(root, "Src/main.c", main_c, sizeof(main_c))) return 2;
  if (!read_text(root, "Inc/config.h", config_h, sizeof(config_h))) return 2;

  int pll = parse_pll_mul(main_c);
  unsigned sysclk = (HSI_HZ / 2) * (pll > 0 ? (unsigned)pll : 0);
  int div = parse_adc_prescaler(main_c);
  int cfgDiv = parse_config_div(config_h);

  printf("PLLMUL=%d -> SYSCLK=%u Hz, active ADC prescaler=/ %d, config ADC_CLOCK_DIV=%d\n",
         pll, sysclk, div, cfgDiv);

  expect(pll == 16, "model sees the real PLL x16 configuration");
  expect(div > 0 && cfgDiv > 0, "ADC prescaler found in main.c and config.h");
  expect(div == cfgDiv, "main.c prescaler and config.h ADC_CLOCK_DIV agree");

  unsigned hz = adc_hz(sysclk, div);
  printf("ADC clock = %u Hz (%u.%03u MHz), limit %u MHz\n",
         hz, hz / 1000000, (hz / 1000) % 1000, ADC_CLOCK_MAX_HZ / 1000000);
  expect(hz > 0 && hz <= ADC_CLOCK_MAX_HZ, "ADC clock stays within 14 MHz");

  /* Healthy control of the checker itself: /6 is accepted, /4 is rejected. */
  expect(adc_hz(64000000u, 6) == 10666666u && adc_hz(64000000u, 6) <= ADC_CLOCK_MAX_HZ,
         "control: /6 at 64 MHz is accepted");
  expect(adc_hz(64000000u, 4) > ADC_CLOCK_MAX_HZ,
         "control: /4 at 64 MHz is rejected");

  printf(failures ? "ADC clock model: %d failure(s)\n" : "ADC clock model: all tests passed\n", failures);
  return failures ? 1 : 0;
}
