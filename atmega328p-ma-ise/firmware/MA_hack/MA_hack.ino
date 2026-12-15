/*==============================================================
  INDUSTRIAL SUPPLY LINE - ADAPTIVE MATERIAL MONITORING & POST
  ATmega328P / Arduino UNO       (REGISTER LEVEL, Arduino IDE sketch)

  NO Wire.h  NO Servo.h  NO DHT.h  NO LiquidCrystal_I2C.h
  Only avr-libc headers are used.

  PIN MAP (from team connection sheet)
  ------------------------------------------------------------
  D2  PD2  DHT11 data          D8   PB0  IR sensor OUT (active LOW)
  D3  PD3  HC-SR04 TRIG        D9   PB1  Servo signal (Timer1 OC1A)
  D4  PD4  HC-SR04 ECHO        D10  PB2  Buzzer (OPTIONAL extra)
  D5  PD5  Green LED           D12  PB4  Kill switch to GND (OPTIONAL extra)
  D6  PD6  Yellow LED          A0   PC0  MQ-6 AO
  D7  PD7  Red LED             A1   PC1  Voltage sensor S
  A4/A5 PC4/PC5  I2C: MPU6050 (0x68) + 16x2 LCD backpack (0x27 or 0x3F)

  PERIPHERAL USE
  ------------------------------------------------------------
  Timer0  CTC, 1 ms system tick (ISR)       Timer1  Fast PWM 50 Hz servo
  Timer2  free-running 0.5 us, echo timing  ADC     gas + battery
  TWI     MPU6050 + LCD                     SLEEP   IDLE between ticks

  STATES : NORMAL / WARNING / CRITICAL  (+ Sensor Fault, POST fail)
  CASES  : 1..10 from the hackathon table (ids 1..10),
           ids 11..22 are generic fallbacks so something sensible
           is always shown even if no table row matches exactly.
==============================================================*/

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/*==============================================================
  1. CONFIGURATION
==============================================================*/

/* ---- pins ---- */
#define DHT_BIT     PD2
#define US_TRIG     PD3
#define US_ECHO     PD4
#define LED_G       PD5
#define LED_Y       PD6
#define LED_R       PD7
#define LED_MASK    ((1<<LED_G)|(1<<LED_Y)|(1<<LED_R))

#define IR_BIT      PB0
#define SERVO_BIT   PB1
#define BUZ_BIT     PB2
#define KILL_BIT    PB4

#define CH_GAS      0
#define CH_VBAT     1

#define MPU_ADDR    0x68

/* ---- optional hardware (set to 0 if not wired) ---- */
#define USE_IR      1
#define USE_BUZZER  1
#define USE_KILL    1

/* ---- temperature thresholds (deg C, DHT11) ---- */
#define T_NORM_LOW    25
#define T_NORM_HIGH   30
#define T_MILD_LOW    35
#define T_MILD_HIGH   40
#define T_HIGH        45          /* > 45 : high temp                */
#define T_C9_LOW      28          /* slow-leak case, widened a little */
#define T_C9_HIGH     40

/* ---- distance thresholds (cm, ultrasonic) ---- */
#define D_SAFE        40          /* > 40 safe                        */
#define D_C3_MIN      30          /* > 30 for case 3                  */
#define D_NEAR        20          /* < 20 near                        */
#define D_VNEAR       10          /* < 10 very near                   */
#define D_FAR         250         /* "no echo within range"           */

/* ---- tilt thresholds (deg) ---- */
#define TILT_STABLE   10.0f       /* < 10 stable                      */
#define TILT_C9_MAX   15.0f       /* case 9 : tilt < 15               */
#define TILT_HIGH     30.0f       /* > 30 high tilt                   */
#define TILT_TOPPLE   60.0f       /* > 60 inverted / toppled          */

/* ---- gyro (raw units, +/-250 dps => 131 LSB per dps) ---- */
#define SUDDEN_RAW    13100       /* 100 dps                          */
#define DRIFT_MIN_RAW 262         /*   2 dps                          */
#define DRIFT_MAX_RAW 6550        /*  50 dps                          */
#define DRIFT_SAMPLES 10          /* 10 x 100 ms = 1 s                */

/* ---- gas : relative to baseline taken in POST ---- */
/* rising : gas >= 1.25 x baseline   high : gas >= 2 x baseline        */
#define GAS_SAT_ADC   1020

/* ---- battery ---- */
#define VBAT_RATIO    5           /* 0-25 V module has a 5:1 divider  */
#define VBAT_LOW10    60          /* 6.0 V (x10)                      */
#define VBAT_PRESENT  20          /* below 2.0 V => USB / not wired   */

/* ---- servo ---- */
#define SERVO_HOME    90
#define KP_FIX        2.0f        /* case 4 corrective gain           */
#define KP_BAL        1.5f        /* case 6 balancing gain            */

/* ---- timing (ms) ---- */
#define T_MPU_MS        100
#define T_US_ACTIVE     100
#define T_US_ECO        200
#define T_DHT_ACTIVE    2000
#define T_DHT_ECO       4000
#define T_GAS_ACTIVE    2000
#define T_GAS_ECO       4000
#define T_GAS_FAST      500       /* case 9 : faster gas sampling     */
#define T_BAT_MS        5000
#define T_TREND_MS      30000
#define T_LCD_MS        250
#define T_PAGE_MS       1500
#define T_UI_MS         50
#define T_DEC_MS        100
#define SERVO_IDLE_MS   800
#define ECO_BL_OFF_MS   30000     /* backlight off after 30 s NORMAL  */
#define LOCK_CLEAR_MS   5000

/*==============================================================
  2. TYPES, IDS, GLOBALS
==============================================================*/

enum { ST_NORMAL = 0, ST_WARNING = 1, ST_CRITICAL = 2 };

#define F_DHT 0x01
#define F_MPU 0x02
#define F_US  0x04
#define F_GAS 0x08

#define US_NOECHO 0xFFFF

/* message / verdict ids : 1..10 = table cases, 11..22 = fallbacks */
static const char s00[] PROGMEM = "Monitoring...";
static const char s01[] PROGMEM = "Stable Normal";
static const char s02[] PROGMEM = "Mild Heat Warn";
static const char s03[] PROGMEM = "Overheat Risk";
static const char s04[] PROGMEM = "Gas Hazard+Tilt";
static const char s05[] PROGMEM = "Toppled:Hazard!";
static const char s06[] PROGMEM = "Balancing...";
static const char s07[] PROGMEM = "Obstacle Ahead";
static const char s08[] PROGMEM = "Heat Src-Retreat";
static const char s09[] PROGMEM = "Leak Suspected";
static const char s10[] PROGMEM = "Recalib. Gyro...";
static const char s11[] PROGMEM = "System Normal";
static const char s12[] PROGMEM = "Toppled!";
static const char s13[] PROGMEM = "Gas Hazard!";
static const char s14[] PROGMEM = "Overheat + Gas!";
static const char s15[] PROGMEM = "High Tilt";
static const char s16[] PROGMEM = "High Temp";
static const char s17[] PROGMEM = "Gas Rising";
static const char s18[] PROGMEM = "Warm Ambient";
static const char s19[] PROGMEM = "Obstacle Near";
static const char s20[] PROGMEM = "Tilt Detected";
static const char s21[] PROGMEM = "Low Battery";
static const char s22[] PROGMEM = "SENSOR FAULT";

static const char * const MSG[] PROGMEM = {
    s00, s01, s02, s03, s04, s05, s06, s07, s08, s09, s10, s11,
    s12, s13, s14, s15, s16, s17, s18, s19, s20, s21, s22
};

/* state of every id : 0 NORMAL, 1 WARNING, 2 CRITICAL */
static const uint8_t ID_STATE[] PROGMEM = {
    0, 0, 1, 2, 2, 2, 1, 1, 1, 1, 1, 0,
    2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 2
};

/* ---- clock ---- */
static volatile uint32_t g_ms = 0;

/* ---- raw sensor data ---- */
static int8_t   g_temp   = 25;       /* DHT11 deg C (primary)        */
static uint8_t  g_hum    = 0;
static int8_t   g_tmpu   = 25;       /* MPU6050 die temp (cross-chk) */
static uint16_t g_gas    = 0;
static uint16_t g_base   = 100;      /* gas baseline                 */
static uint16_t g_dist   = D_FAR;    /* median-filtered cm           */
static uint16_t g_dhist[3] = {D_FAR, D_FAR, D_FAR};
static uint8_t  g_dhi    = 0;
static uint8_t  g_ir     = 0;
static uint16_t g_vbat10 = 0;

static int16_t  ax, ay, az, gx, gy, gz;
static int16_t  gbx = 0, gby = 0, gbz = 0;       /* gyro bias       */
static float    g_roll = 0, g_pitch = 0, g_tilt = 0;
static int32_t  g_gyromax = 0;

/* ---- derived flags ---- */
static uint32_t g_sudden_until = 0;
static uint8_t  g_drift_cnt = 0;
static uint8_t  g_drift = 0;
static uint32_t g_c10_until = 0;
static uint32_t g_last_recal = 0;

/* ---- faults ---- */
static uint8_t g_fault = 0;
static uint8_t f_dht = 0, f_mpu = 0, f_us = 0, f_gas = 0;

/* ---- decision ---- */
static uint8_t  g_id = 11;           /* committed verdict id         */
static uint8_t  g_cand = 0xFF, g_cand_n = 0;
static uint8_t  g_eff = 11;          /* id after lock handling       */
static uint8_t  g_state = ST_NORMAL;
static uint8_t  g_locked = 0, g_lock_id = 0;
static uint32_t g_safe_since = 0;
static int8_t   g_trend = 0, g_trend_prev = 25;

/* ---- servo ---- */
static uint8_t  g_servo_angle = 254; /* 254 = unknown/stopped        */
static uint8_t  g_servo_att = 0;
static uint32_t g_servo_t = 0;

/* ---- LCD ---- */
static uint8_t  lcd_addr = 0x27;
static uint8_t  lcd_bl = 0x08;
static char     lcd_cache[2][17];
static uint8_t  g_bl_off = 0;
static uint32_t g_normal_since = 0;
static uint8_t  g_page = 0;
static uint32_t g_page_t = 0;

/* ---- task timers ---- */
static uint32_t t_mpu, t_us, t_dht, t_gas, t_bat, t_trend, t_lcd, t_ui, t_dec;

static uint8_t g_twi_err = 0;

/*==============================================================
  3. SYSTEM TICK  (Timer0, 1 ms)
==============================================================*/

ISR(TIMER0_COMPA_vect)
{
    g_ms++;
}

static uint32_t now_ms(void)
{
    uint8_t s = SREG;
    cli();
    uint32_t v = g_ms;
    SREG = s;
    return v;
}

static void timers_init(void)
{
    /* Timer0: CTC, /64 -> 250 kHz, OCR0A=249 -> 1 kHz */
    TCCR0A = (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00);
    OCR0A  = 249;
    TCNT0  = 0;
    TIMSK0 = (1 << OCIE0A);          /* only compare-A interrupt */

    /* Timer2: normal mode, /8 -> 2 MHz (0.5 us per count) */
    TCCR2A = 0;
    TCCR2B = (1 << CS21);
    TIMSK2 = 0;

    /* Timer1: Fast PWM mode 14, /8, TOP=39999 -> 50 Hz.
       Output stays DISCONNECTED until servo is attached.    */
    TCCR1A = (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1   = 39999;
    OCR1A  = 3000;
}

/*==============================================================
  4. GPIO + POWER SETUP
==============================================================*/

static void gpio_init(void)
{
    /* PORTD: TRIG + 3 LEDs outputs, DHT/ECHO inputs */
    DDRD  |= (1 << US_TRIG) | LED_MASK;
    DDRD  &= ~((1 << DHT_BIT) | (1 << US_ECHO));
    PORTD &= ~((1 << US_TRIG) | LED_MASK);
    PORTD |= (1 << DHT_BIT);                    /* DHT idle high */

    /* PORTB: servo + buzzer outputs, IR + kill inputs w/ pull-up */
    DDRB  |= (1 << SERVO_BIT) | (1 << BUZ_BIT) | (1 << PB5);
    DDRB  &= ~((1 << IR_BIT) | (1 << KILL_BIT));
    PORTB |= (1 << IR_BIT) | (1 << KILL_BIT);
    PORTB &= ~((1 << SERVO_BIT) | (1 << BUZ_BIT) | (1 << PB5)); /* PB5 = D13 */

    /* unused pins: input + pull-up (no floating inputs) */
    DDRC  &= ~((1 << PC2) | (1 << PC3));
    PORTC |=  (1 << PC2) | (1 << PC3);
    DDRB  &= ~(1 << PB3);
    PORTB |=  (1 << PB3);

    /* power saving: disable digital buffers on analog pins,
       shut unused peripherals                                   */
    DIDR0 = (1 << ADC0D) | (1 << ADC1D);
    PRR  |= (1 << PRSPI) | (1 << PRUSART0);
}

static void led_set(uint8_t g, uint8_t y, uint8_t r)
{
    uint8_t v = 0;
    if (g) v |= (1 << LED_G);
    if (y) v |= (1 << LED_Y);
    if (r) v |= (1 << LED_R);
    PORTD = (PORTD & ~LED_MASK) | v;
}

static void buz(uint8_t on)
{
#if USE_BUZZER
    if (on) PORTB |= (1 << BUZ_BIT);
    else    PORTB &= ~(1 << BUZ_BIT);
#else
    (void)on;
#endif
}

/*==============================================================
  5. ADC
==============================================================*/

static uint16_t adc_read(uint8_t ch)
{
    uint8_t i;
    uint32_t sum = 0;

    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    ADMUX  = (1 << REFS0) | (ch & 0x07);
    _delay_us(20);

    ADCSRA |= (1 << ADSC);                     /* dummy conversion */
    while (ADCSRA & (1 << ADSC));
    (void)ADC;

    for (i = 0; i < 4; i++)
    {
        ADCSRA |= (1 << ADSC);
        while (ADCSRA & (1 << ADSC));
        sum += ADC;
    }

    ADCSRA &= ~(1 << ADEN);                    /* ADC off = saves power */
    return (uint16_t)(sum / 4);
}

static uint16_t vbat_read10(void)
{
    uint32_t a = adc_read(CH_VBAT);
    return (uint16_t)((a * 50UL * VBAT_RATIO) / 1023UL);   /* volts x10 */
}

/*==============================================================
  6. TWI (I2C) DRIVER WITH TIME-OUTS
==============================================================*/

static void twi_init(void)
{
    TWSR = 0x00;
    TWBR = 72;                       /* 100 kHz @ 16 MHz */
    TWCR = (1 << TWEN);
}

static uint8_t twi_wait(void)
{
    uint16_t n = 30000;
    while (!(TWCR & (1 << TWINT)))
    {
        if (--n == 0)
        {
            g_twi_err = 1;
            TWCR = 0;                /* release a hung bus */
            TWCR = (1 << TWEN);
            return 0;
        }
    }
    return 1;
}

static uint8_t twi_start(void)
{
    uint8_t s;
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait()) return 0;
    s = TWSR & 0xF8;
    return (s == 0x08 || s == 0x10);
}

static void twi_stop(void)
{
    uint16_t n = 30000;
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    while ((TWCR & (1 << TWSTO)) && --n);
}

static uint8_t twi_tx(uint8_t d, uint8_t expect)
{
    TWDR = d;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0;
    return ((TWSR & 0xF8) == expect);
}

static uint8_t twi_addr_w(uint8_t a) { return twi_tx((uint8_t)(a << 1), 0x18); }
static uint8_t twi_addr_r(uint8_t a) { return twi_tx((uint8_t)((a << 1) | 1), 0x40); }

static uint8_t twi_rx(uint8_t ack)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
    if (!twi_wait()) return 0;
    return TWDR;
}

static uint8_t twi_probe(uint8_t a)
{
    uint8_t ok;
    g_twi_err = 0;
    if (!twi_start()) return 0;
    ok = twi_addr_w(a);
    twi_stop();
    return ok;
}

/*==============================================================
  7. LCD 16x2 (PCF8574 I2C backpack, 4-bit mode)
     P0=RS P1=RW P2=EN P3=BL P4..P7=D4..D7
==============================================================*/

static uint8_t lcd_exp(uint8_t b1, uint8_t b2)
{
    g_twi_err = 0;
    if (!twi_start()) return 0;
    if (!twi_addr_w(lcd_addr)) { twi_stop(); return 0; }
    if (!twi_tx(b1, 0x28))     { twi_stop(); return 0; }
    if (!twi_tx(b2, 0x28))     { twi_stop(); return 0; }
    twi_stop();
    return 1;
}

static void lcd_nib(uint8_t nib, uint8_t rs)
{
    uint8_t b = (uint8_t)((nib & 0x0F) << 4) | lcd_bl | (rs ? 0x01 : 0x00);
    lcd_exp(b | 0x04, b);            /* EN high then low */
}

static void lcd_cmd(uint8_t c)
{
    lcd_nib(c >> 4, 0);
    lcd_nib(c & 0x0F, 0);
    if (c <= 0x03) _delay_ms(2); else _delay_us(50);
}

static void lcd_dat(uint8_t d)
{
    lcd_nib(d >> 4, 1);
    lcd_nib(d & 0x0F, 1);
}

static void lcd_invalidate(void)
{
    memset(lcd_cache, 1, sizeof(lcd_cache));
    lcd_cache[0][16] = 0;
    lcd_cache[1][16] = 0;
}

static uint8_t lcd_detect(void)
{
    if (twi_probe(0x27)) { lcd_addr = 0x27; return 1; }
    if (twi_probe(0x3F)) { lcd_addr = 0x3F; return 1; }
    return 0;
}

static void lcd_init(void)
{
    _delay_ms(50);
    lcd_nib(0x03, 0); _delay_ms(5);
    lcd_nib(0x03, 0); _delay_us(150);
    lcd_nib(0x03, 0); _delay_us(150);
    lcd_nib(0x02, 0);
    lcd_cmd(0x28);                   /* 4-bit, 2 lines   */
    lcd_cmd(0x0C);                   /* display on       */
    lcd_cmd(0x06);                   /* entry mode       */
    lcd_cmd(0x01);                   /* clear            */
    lcd_invalidate();
}

static void lcd_set_bl(uint8_t on)
{
    lcd_bl = on ? 0x08 : 0x00;
    lcd_exp(lcd_bl, lcd_bl);
}

/* print a RAM string on a row, padded to 16, only if changed */
static void lcd_put(uint8_t row, const char *s)
{
    char tmp[17];
    uint8_t i = 0;
    while (i < 16 && s[i]) { tmp[i] = s[i]; i++; }
    while (i < 16) tmp[i++] = ' ';
    tmp[16] = 0;

    if (memcmp(tmp, lcd_cache[row], 16) == 0) return;
    memcpy(lcd_cache[row], tmp, 17);

    lcd_cmd(row ? 0xC0 : 0x80);
    for (i = 0; i < 16; i++) lcd_dat((uint8_t)tmp[i]);
}

static void lcd_put_P(uint8_t row, PGM_P p)
{
    char tmp[17];
    strncpy_P(tmp, p, 16);
    tmp[16] = 0;
    lcd_put(row, tmp);
}

/*==============================================================
  8. DHT11  (bit-banged, timing critical)
==============================================================*/

static uint8_t dht_wait(uint8_t level, uint8_t max_us)
{
    uint8_t us = 0;
    while ((((PIND >> DHT_BIT) & 1) != level))
    {
        if (++us > max_us) return 0;
        _delay_us(1);
    }
    return 1;
}

static uint8_t dht_read(int8_t *t, uint8_t *h)
{
    uint8_t d[5] = {0, 0, 0, 0, 0};
    uint8_t i, ok;
    uint8_t sreg = SREG;

    /* start: pull low >= 18 ms */
    DDRD  |= (1 << DHT_BIT);
    PORTD &= ~(1 << DHT_BIT);
    _delay_ms(20);

    cli();                                      /* timing critical */
    PORTD |= (1 << DHT_BIT);
    DDRD  &= ~(1 << DHT_BIT);                   /* release, pull-up */
    _delay_us(30);

    ok = dht_wait(0, 100) && dht_wait(1, 100) && dht_wait(0, 100);

    for (i = 0; ok && i < 40; i++)
    {
        ok = dht_wait(1, 100);
        if (!ok) break;
        _delay_us(40);
        d[i >> 3] <<= 1;
        if (PIND & (1 << DHT_BIT)) d[i >> 3] |= 1;
        ok = dht_wait(0, 100);
    }
    SREG = sreg;

    if (!ok) return 0;
    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return 0;
    if (d[2] > 60 || d[0] > 100) return 0;

    *h = d[0];
    *t = (int8_t)d[2];
    return 1;
}

/*==============================================================
  9. ULTRASONIC HC-SR04 (Timer2 measures the echo width)
==============================================================*/

static uint16_t us_read(void)
{
    uint16_t n = 0, ovf = 0;
    uint8_t cnt;
    uint32_t ticks;

    PORTD &= ~(1 << US_TRIG);
    _delay_us(2);
    PORTD |= (1 << US_TRIG);
    _delay_us(10);
    PORTD &= ~(1 << US_TRIG);

    /* echo must start: if not, sensor is missing / dead */
    while (!(PIND & (1 << US_ECHO)))
    {
        _delay_us(1);
        if (++n > 2500) return US_NOECHO;
    }

    TCNT2 = 0;
    TIFR2 = (1 << TOV2);

    while (PIND & (1 << US_ECHO))
    {
        if (TIFR2 & (1 << TOV2))
        {
            TIFR2 = (1 << TOV2);
            if (++ovf >= 94) return D_FAR;      /* > ~2 m : clear */
        }
    }

    cnt = TCNT2;
    if ((TIFR2 & (1 << TOV2)) && cnt < 128) ovf++;

    ticks = ((uint32_t)ovf << 8) | cnt;         /* 0.5 us units */
    return (uint16_t)((ticks / 2) / 58);        /* us / 58 = cm */
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
}

/*==============================================================
  10. MPU6050
==============================================================*/

static uint8_t mpu_write(uint8_t reg, uint8_t val)
{
    g_twi_err = 0;
    if (!twi_start()) return 0;
    if (!twi_addr_w(MPU_ADDR))  { twi_stop(); return 0; }
    if (!twi_tx(reg, 0x28))     { twi_stop(); return 0; }
    if (!twi_tx(val, 0x28))     { twi_stop(); return 0; }
    twi_stop();
    return 1;
}

static uint8_t mpu_read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    g_twi_err = 0;
    if (!twi_start()) return 0;
    if (!twi_addr_w(MPU_ADDR))  { twi_stop(); return 0; }
    if (!twi_tx(reg, 0x28))     { twi_stop(); return 0; }
    if (!twi_start())           { twi_stop(); return 0; }
    if (!twi_addr_r(MPU_ADDR))  { twi_stop(); return 0; }
    for (i = 0; i < len; i++) buf[i] = twi_rx(i < (uint8_t)(len - 1));
    twi_stop();
    return !g_twi_err;
}

static uint8_t mpu_init(void)
{
    if (!mpu_write(0x6B, 0x01)) return 0;       /* wake, PLL clock   */
    _delay_ms(10);
    if (!mpu_write(0x1A, 0x03)) return 0;       /* DLPF 44 Hz        */
    if (!mpu_write(0x1B, 0x00)) return 0;       /* gyro  +/-250 dps  */
    if (!mpu_write(0x1C, 0x00)) return 0;       /* accel +/-2 g      */
    return 1;
}

static uint8_t mpu_whoami(uint8_t *id)
{
    return mpu_read(0x75, id, 1);
}

static uint8_t mpu_sample(void)
{
    uint8_t b[14];
    int16_t traw;
    if (!mpu_read(0x3B, b, 14)) return 0;
    ax   = (int16_t)((b[0]  << 8) | b[1]);
    ay   = (int16_t)((b[2]  << 8) | b[3]);
    az   = (int16_t)((b[4]  << 8) | b[5]);
    traw = (int16_t)((b[6]  << 8) | b[7]);
    gx   = (int16_t)((b[8]  << 8) | b[9]);
    gy   = (int16_t)((b[10] << 8) | b[11]);
    gz   = (int16_t)((b[12] << 8) | b[13]);
    g_tmpu = (int8_t)(traw / 340.0f + 36.53f);
    return 1;
}

/* average gyro at rest = zero-rate offset */
static uint8_t mpu_calibrate(void)
{
    uint8_t i;
    int32_t sx = 0, sy = 0, sz = 0;
    for (i = 0; i < 64; i++)
    {
        if (!mpu_sample()) return 0;
        sx += gx; sy += gy; sz += gz;
        _delay_ms(5);
    }
    gbx = (int16_t)(sx / 64);
    gby = (int16_t)(sy / 64);
    gbz = (int16_t)(sz / 64);
    return 1;
}

static void motion_process(uint32_t t)
{
    float fx = ax, fy = ay, fz = az;
    int32_t a, b, c;

    g_roll  = atan2(fy, fz) * 57.2958f;
    g_pitch = atan2(-fx, sqrt(fy * fy + fz * fz)) * 57.2958f;
    g_tilt  = fabs(g_roll);
    if (fabs(g_pitch) > g_tilt) g_tilt = fabs(g_pitch);

    a = labs((int32_t)gx - gbx);
    b = labs((int32_t)gy - gby);
    c = labs((int32_t)gz - gbz);
    g_gyromax = a;
    if (b > g_gyromax) g_gyromax = b;
    if (c > g_gyromax) g_gyromax = c;

    if (g_gyromax > SUDDEN_RAW) g_sudden_until = t + 3000;   /* latch 3 s */

    /* drift: accel says level, gyro still reports slow rotation */
    if (g_tilt < TILT_STABLE &&
        g_gyromax >= DRIFT_MIN_RAW && g_gyromax <= DRIFT_MAX_RAW)
    {
        if (g_drift_cnt < 255) g_drift_cnt++;
    }
    else g_drift_cnt = 0;
    g_drift = (g_drift_cnt >= DRIFT_SAMPLES);
}

/*==============================================================
  11. SERVO (Timer1 hardware PWM)
==============================================================*/

static void servo_stop(void)
{
    TCCR1A &= ~(1 << COM1A1);                   /* disconnect pin */
    PORTB  &= ~(1 << SERVO_BIT);
    g_servo_att   = 0;
    g_servo_angle = 254;
}

static void servo_set(uint8_t angle)
{
    if (angle > 180) angle = 180;
    if (angle == g_servo_angle) return;

    OCR1A = 2000 + (uint16_t)(((uint32_t)angle * 2000UL) / 180UL);  /* 1-2 ms */
    TCCR1A |= (1 << COM1A1);
    g_servo_att   = 1;
    g_servo_angle = angle;
    g_servo_t     = now_ms();
}

/* release the servo when idle (saves holding current) */
static void servo_service(uint32_t t)
{
    if (g_servo_att && g_state != ST_CRITICAL && (t - g_servo_t) > SERVO_IDLE_MS)
    {
        TCCR1A &= ~(1 << COM1A1);
        PORTB  &= ~(1 << SERVO_BIT);
        g_servo_att = 0;           /* angle kept: no re-attach if same */
    }
}

static uint8_t corr_angle(float kp)
{
    float err = (fabs(g_roll) >= fabs(g_pitch)) ? g_roll : g_pitch;
    float a = SERVO_HOME - err * kp;
    if (a < 0)   a = 0;
    if (a > 180) a = 180;
    return (uint8_t)((((int)a + 2) / 5) * 5);   /* 5 deg steps */
}

/*==============================================================
  12. FAULT TRACKING
==============================================================*/

static void fault_update(uint8_t bit, uint8_t ok, uint8_t *cnt, uint8_t limit)
{
    if (ok) { *cnt = 0; g_fault &= ~bit; }
    else
    {
        if (*cnt < limit) (*cnt)++;
        if (*cnt >= limit) g_fault |= bit;
    }
}

/*==============================================================
  13. SENSOR TASKS
==============================================================*/

static void task_motion(uint32_t t)
{
    uint8_t ok = mpu_sample();
    fault_update(F_MPU, ok, &f_mpu, 3);
    if (ok) motion_process(t);
#if USE_IR
    g_ir = (PINB & (1 << IR_BIT)) ? 0 : 1;      /* module is active LOW */
#endif
}

static void task_us(void)
{
    uint16_t d = us_read();
    if (d == US_NOECHO)
    {
        fault_update(F_US, 0, &f_us, 5);
        return;
    }
    fault_update(F_US, 1, &f_us, 5);
    g_dhist[g_dhi] = d;
    g_dhi = (uint8_t)((g_dhi + 1) % 3);
    g_dist = median3(g_dhist[0], g_dhist[1], g_dhist[2]);
}

static void task_gas(void)
{
    uint16_t raw = adc_read(CH_GAS);
    fault_update(F_GAS, (raw > 0), &f_gas, 3);
    g_gas = raw;

    /* slow baseline tracking only while calm (handles sensor warm-up) */
    if (g_state == ST_NORMAL && raw > 0 && (uint32_t)raw * 100UL < (uint32_t)g_base * 115UL)
    {
        int16_t delta = ((int16_t)raw - (int16_t)g_base) / 16;
        g_base = (uint16_t)((int16_t)g_base + delta);
        if (g_base < 10) g_base = 10;
    }
}

static void task_dht(void)
{
    int8_t t; uint8_t h;
    uint8_t ok = dht_read(&t, &h);
    fault_update(F_DHT, ok, &f_dht, 3);
    if (ok) { g_temp = t; g_hum = h; }
}

/*==============================================================
  14. DECISION LOGIC  (10 table cases + fallbacks)
==============================================================*/

static uint8_t decide_raw(uint32_t t)
{
    uint8_t gasNormal = ((uint16_t)(g_gas * 4) < (uint16_t)(g_base * 5));
    uint8_t gasRising = !gasNormal;                         /* >= 1.25x */
    uint8_t gasHigh   = (g_gas >= (uint16_t)(g_base * 2)) || (g_gas >= GAS_SAT_ADC);

    uint8_t stable    = (g_tilt < TILT_STABLE);
    uint8_t near20    = (g_dist < D_NEAR)  || g_ir;
    uint8_t vnear10   = (g_dist < D_VNEAR) || g_ir;
    uint8_t farOk     = (g_dist > D_SAFE)  && !g_ir;
    uint8_t sudden    = (t < g_sudden_until);
    int8_t  T         = g_temp;
    uint8_t lowBat    = (g_vbat10 >= VBAT_PRESENT && g_vbat10 < VBAT_LOW10);

    /* sensor fault: never trust the readings (scenario 7) */
    if (g_fault) return 22;

    /* ---- CRITICAL table cases ---- */
    if (g_tilt >= TILT_TOPPLE && gasHigh && near20)                         return 5;
    if (g_tilt >  TILT_HIGH   && gasHigh)                                   return 4;
    if (T > T_HIGH && gasRising && stable && g_dist > D_C3_MIN)             return 3;

    /* ---- gyro recalibration is shown for a while once started ---- */
    if (t < g_c10_until)                                                    return 10;

    /* ---- WARNING table cases ---- */
    if (sudden && T > T_MILD_HIGH && gasNormal && farOk)                    return 8;
    if (vnear10 && stable && gasNormal && T < T_MILD_LOW)                   return 7;
    if (gasRising && !gasHigh && T >= T_C9_LOW && T <= T_C9_HIGH &&
        g_dist >= D_NEAR && g_dist <= D_SAFE && g_tilt < TILT_C9_MAX)       return 9;
    if (g_tilt >= TILT_STABLE && g_tilt < TILT_HIGH && gasNormal &&
        T < T_MILD_LOW && farOk)                                            return 6;
    if (g_drift && stable && gasNormal && T < T_MILD_LOW && farOk)          return 10;
    if (T >= T_MILD_LOW && T <= T_MILD_HIGH && gasNormal && farOk && stable) return 2;

    /* ---- NORMAL table case ---- */
    if (T >= T_NORM_LOW && T <= T_NORM_HIGH && gasNormal && farOk && stable) return 1;

    /* ---- fallbacks so every situation is classified ---- */
    if (g_tilt >= TILT_TOPPLE)               return 12;
    if (gasHigh)                             return 13;
    if (T > T_HIGH && gasRising)             return 14;
    if (g_tilt >= TILT_HIGH)                 return 15;
    if (T > T_MILD_HIGH)                     return 16;
    if (gasRising)                           return 17;
    if (near20)                              return 19;
    if (T >= T_MILD_LOW)                     return 18;
    if (g_tilt >= TILT_STABLE)               return 20;
    if (lowBat)                              return 21;
    return 11;
}

static void decide(uint32_t t)
{
    uint8_t id = decide_raw(t);
    uint8_t gasNormal = ((uint16_t)(g_gas * 4) < (uint16_t)(g_base * 5));

    /* critical / fault verdicts are accepted at once; others need
       3 identical decisions (300 ms) so the display does not flicker */
    if (pgm_read_byte(&ID_STATE[id]) == ST_CRITICAL)
    {
        g_id = id; g_cand = id; g_cand_n = 0;
    }
    else if (id == g_id) { g_cand = id; g_cand_n = 0; }
    else if (id == g_cand)
    {
        if (++g_cand_n >= 3) { g_id = id; g_cand_n = 0; }
    }
    else { g_cand = id; g_cand_n = 1; }

    /* topple = LOCK system until upright & gas normal for 5 s */
    if (g_id == 5 || g_id == 12) { g_locked = 1; g_lock_id = g_id; g_safe_since = 0; }

    if (g_locked)
    {
        if (g_tilt < TILT_STABLE && gasNormal && !g_fault)
        {
            if (g_safe_since == 0) g_safe_since = t ? t : 1;
            if ((t - g_safe_since) >= LOCK_CLEAR_MS) { g_locked = 0; g_safe_since = 0; }
        }
        else g_safe_since = 0;
    }

    g_eff   = g_locked ? g_lock_id : g_id;
    g_state = pgm_read_byte(&ID_STATE[g_eff]);
}

/*==============================================================
  15. ACTUATOR RESPONSES (per case)
==============================================================*/

static void lcd_refresh(uint32_t t);

static void actuate(uint32_t t)
{
    switch (g_eff)
    {
        case 1:  servo_set(SERVO_HOME);                        break; /* normal, low power  */
        case 2:  /* mild heat: warning only, NO motion */      break;
        case 3:  servo_set(SERVO_HOME + 90);                   break; /* rotate 90 deg away */
        case 4:  servo_set(corr_angle(KP_FIX));                break; /* back to upright    */
        case 5:  servo_stop();                                 break; /* stop + lock        */
        case 6:  servo_set(corr_angle(KP_BAL));                break; /* balancing          */
        case 7:  servo_stop();                                 break; /* stop movement      */
        case 8:  servo_stop();                                 break; /* stop / retreat     */
        case 9:  servo_set(SERVO_HOME);                        break; /* keep upright       */
        case 10:
            servo_set(SERVO_HOME);
            if ((t - g_last_recal) > 6000)
            {
                g_last_recal = t;
                g_c10_until  = t + 2000;
                lcd_refresh(t);                    /* show message first */
                mpu_calibrate();                   /* new zero-rate offset */
                g_drift_cnt = 0;
                g_drift = 0;
            }
            break;

        /* ---- fallbacks ---- */
        case 12: servo_stop();                                 break;
        case 13:
        case 14: servo_set(SERVO_HOME + 90);                   break; /* isolate source     */
        case 15:
        case 20: servo_set(corr_angle(KP_BAL));                break;
        case 22: servo_stop();                                 break; /* never act on bad data */
        default: servo_set(SERVO_HOME);                        break;
    }
}

/*==============================================================
  16. LEDs + BUZZER PATTERNS
==============================================================*/

static void ui_outputs(uint32_t t)
{
    uint8_t g = 0, y = 0, r = 0, b = 0;

    if (g_eff == 22)                                 /* sensor fault   */
    {
        r = ((t / 400) % 2);
        y = !r;
        b = ((t % 1600) < 100);
    }
    else if (g_state == ST_CRITICAL)
    {
        if (g_eff == 5 || g_eff == 12) r = ((t / 100) % 2);   /* FAST flash */
        else                           r = ((t / 250) % 2);
        b = r;
    }
    else if (g_state == ST_WARNING)
    {
        y = ((t / 500) % 2);                         /* slow blink     */
    }
    else g = 1;                                      /* solid green    */

    led_set(g, y, r);
    buz(b);
}

/*==============================================================
  17. LCD SCREENS
==============================================================*/

static const char *state_tag(void)
{
    if (g_state == ST_CRITICAL) return "CRT";
    if (g_state == ST_WARNING)  return "WRN";
    return "NRM";
}

static void lcd_refresh(uint32_t t)
{
    char b[20];
    uint8_t eco = (g_state == ST_NORMAL && !g_fault);

    /* line 0 : message of the active case */
    lcd_put_P(0, (PGM_P)pgm_read_word(&MSG[g_eff]));

    /* line 1 : fault name OR rotating values page */
    if (g_eff == 22)
    {
        if (g_fault & F_DHT)      lcd_put_P(1, PSTR("DHT11 FAULT"));
        else if (g_fault & F_MPU) lcd_put_P(1, PSTR("MPU6050 FAULT"));
        else if (g_fault & F_US)  lcd_put_P(1, PSTR("ULTRASONIC FAULT"));
        else                      lcd_put_P(1, PSTR("MQ6 GAS FAULT"));
        return;
    }

    if ((t - g_page_t) >= T_PAGE_MS) { g_page_t = t; g_page = (uint8_t)((g_page + 1) % 5); }

    switch (g_page)
    {
        case 0:
            if (g_dist >= 200) snprintf(b, sizeof(b), "%s T%d G%u D--", state_tag(), g_temp, g_gas);
            else               snprintf(b, sizeof(b), "%s T%d G%u D%u", state_tag(), g_temp, g_gas, g_dist);
            break;
        case 1:
            snprintf(b, sizeof(b), "H%u%% Tilt%d %u.%uV", g_hum, (int)g_tilt,
                     g_vbat10 / 10, g_vbat10 % 10);
            break;
        case 2:
            snprintf(b, sizeof(b), "R%d P%d W%ddps", (int)g_roll, (int)g_pitch,
                     (int)(g_gyromax / 131));
            break;
        case 3:
            snprintf(b, sizeof(b), "MPU%d DHT%d e%+d", g_tmpu, g_temp, (int)(g_tmpu - g_temp));
            break;
        default:
            snprintf(b, sizeof(b), "%s S%us Tr%+d", eco ? "ECO" : "ACT",
                     (unsigned)((eco ? T_DHT_ECO : T_DHT_ACTIVE) / 1000), g_trend);
            break;
    }
    lcd_put(1, b);
}

/* backlight = a power-saving mode in NORMAL */
static void backlight_service(uint32_t t)
{
    if (g_state == ST_NORMAL && !g_fault)
    {
        if (!g_bl_off && (t - g_normal_since) > ECO_BL_OFF_MS)
        {
            lcd_set_bl(0);
            g_bl_off = 1;
        }
    }
    else
    {
        g_normal_since = t;
        if (g_bl_off) { lcd_set_bl(1); g_bl_off = 0; }
    }
}

/*==============================================================
  18. POST  (Power-On Self-Test)
==============================================================*/

static void post_fail(PGM_P name)
{
    char b[20];
    lcd_put_P(0, PSTR("POST FAIL"));
    snprintf_P(b, sizeof(b), PSTR("%S FAULT"), name);
    lcd_put(1, b);
    led_set(0, 0, 1);
    buz(1);
}

static void post_step(PGM_P l0, PGM_P l1)
{
    lcd_put_P(0, l0);
    lcd_put_P(1, l1);
}

/* returns 0 = PASS, otherwise code of the failed block:
   1 LCD  2 MPU6050  3 DHT11  4 ULTRASONIC  5 MQ-6          */
static uint8_t post(void)
{
    uint8_t i, ok;
    uint8_t id = 0;
    char b[20];

    led_set(0, 0, 0); buz(0); servo_stop();

    /* indicators test */
    led_set(1, 0, 0); _delay_ms(150);
    led_set(0, 1, 0); _delay_ms(150);
    led_set(0, 0, 1); buz(1); _delay_ms(150);
    buz(0); led_set(0, 0, 0);

    /* 1. LCD */
    if (!lcd_detect()) return 1;
    lcd_init();
    lcd_set_bl(1);
    post_step(PSTR("POST START"), PSTR("LCD OK"));
    _delay_ms(500);

    /* 2. MPU6050 */
    post_step(PSTR("POST: MPU6050"), PSTR("Checking..."));
    if (!mpu_init() || !mpu_whoami(&id) || id == 0x00 || id == 0xFF)
    { post_fail(PSTR("MPU6050")); return 2; }
    post_step(PSTR("MPU6050 OK"), PSTR("Keep still..."));
    if (!mpu_calibrate())
    { post_fail(PSTR("MPU6050")); return 2; }
    if (!mpu_sample())
    { post_fail(PSTR("MPU6050")); return 2; }
    motion_process(0);
    g_drift_cnt = 0;
    _delay_ms(300);

    /* 3. DHT11 (needs >= 1 s after power-up, 3 tries) */
    post_step(PSTR("POST: DHT11"), PSTR("Checking..."));
    _delay_ms(1000);
    ok = 0;
    for (i = 0; i < 3; i++)
    {
        if (dht_read(&g_temp, &g_hum)) { ok = 1; break; }
        _delay_ms(1100);
    }
    if (!ok) { post_fail(PSTR("DHT11")); return 3; }
    g_trend_prev = g_temp;
    snprintf(b, sizeof(b), "T%dC H%u%% OK", g_temp, g_hum);
    post_step(PSTR("DHT11 OK"), PSTR(""));
    lcd_put(1, b);
    _delay_ms(500);

    /* 4. Ultrasonic */
    post_step(PSTR("POST: ULTRASONIC"), PSTR("Checking..."));
    ok = 0;
    for (i = 0; i < 3; i++)
    {
        uint16_t d = us_read();
        if (d != US_NOECHO) { ok = 1; g_dist = d; break; }
        _delay_ms(60);
    }
    if (!ok) { post_fail(PSTR("ULTRASONIC")); return 4; }
    g_dhist[0] = g_dhist[1] = g_dhist[2] = g_dist;
    snprintf(b, sizeof(b), "Dist %u cm OK", g_dist);
    post_step(PSTR("ULTRASONIC OK"), PSTR(""));
    lcd_put(1, b);
    _delay_ms(500);

    /* 5. MQ-6 : sanity check + baseline (16 samples, 1.6 s) */
    post_step(PSTR("POST: MQ-6 GAS"), PSTR("Baseline..."));
    {
        uint32_t sum = 0;
        uint16_t first = adc_read(CH_GAS);
        if (first == 0 || first >= GAS_SAT_ADC)
        { post_fail(PSTR("MQ6 GAS")); return 5; }
        for (i = 0; i < 16; i++) { sum += adc_read(CH_GAS); _delay_ms(100); }
        g_base = (uint16_t)(sum / 16);
        if (g_base < 10) g_base = 10;
        g_gas = g_base;
    }
    snprintf(b, sizeof(b), "Base %u OK", g_base);
    post_step(PSTR("MQ-6 OK"), PSTR(""));
    lcd_put(1, b);
    _delay_ms(500);

    /* 6. IR (digital - state only) + 7. battery */
#if USE_IR
    g_ir = (PINB & (1 << IR_BIT)) ? 0 : 1;
#endif
    g_vbat10 = vbat_read10();
    if (g_vbat10 >= VBAT_PRESENT)
        snprintf(b, sizeof(b), "IR OK Bat %u.%uV", g_vbat10 / 10, g_vbat10 % 10);
    else
        snprintf(b, sizeof(b), "IR OK Bat USB");
    post_step(PSTR("POST: IR/BAT"), PSTR(""));
    lcd_put(1, b);
    _delay_ms(600);

    /* 8. Actuator test (servo has no feedback: commanded sweep) */
    post_step(PSTR("POST: SERVO"), PSTR("Sweep test..."));
    servo_set(60);  _delay_ms(450);
    servo_set(120); _delay_ms(450);
    servo_set(SERVO_HOME); _delay_ms(450);
    servo_stop();

    /* PASS */
    post_step(PSTR("POST PASS"), PSTR("SYSTEM READY"));
    led_set(1, 0, 0);
    _delay_ms(1200);
    led_set(0, 0, 0);
    return 0;
}

/* fault indication on the LED board: red blinks <code> times */
static void post_fault_wait(uint8_t code)
{
    uint8_t rep, k;
    for (rep = 0; rep < 3; rep++)
    {
        for (k = 0; k < code; k++)
        {
            led_set(0, 0, 1); buz(1); _delay_ms(200);
            led_set(0, 0, 0); buz(0); _delay_ms(200);
        }
        _delay_ms(1000);
    }
}

/*==============================================================
  19. STARTUP / KILL SWITCH
==============================================================*/

static void runtime_init(void)
{
    uint32_t t = now_ms();
    g_fault = 0; f_dht = f_mpu = f_us = f_gas = 0;
    g_id = 11; g_eff = 11; g_cand = 0xFF; g_cand_n = 0;
    g_state = ST_NORMAL; g_locked = 0; g_safe_since = 0;
    g_sudden_until = 0; g_c10_until = 0; g_last_recal = 0;
    g_bl_off = 0; g_normal_since = t;
    g_page = 0; g_page_t = t;
    t_mpu = t_us = t_dht = t_gas = t_bat = t_trend = t_lcd = t_ui = t_dec = t;
    lcd_invalidate();
    servo_stop();
}

static void startup(void)
{
    uint8_t code;
    do
    {
        code = post();
        if (code) post_fault_wait(code);   /* normal operation stays blocked */
    }
    while (code);
    runtime_init();
}

static uint8_t kill_pressed(void)
{
#if USE_KILL
    if (PINB & (1 << KILL_BIT)) return 0;
    _delay_ms(20);                          /* debounce */
    return !(PINB & (1 << KILL_BIT));
#else
    return 0;
#endif
}

static void kill_mode(void)
{
    servo_stop();
    led_set(0, 0, 1);
    buz(0);
    lcd_set_bl(1);
    lcd_put_P(0, PSTR("KILL SWITCH ON"));
    lcd_put_P(1, PSTR("Release->reboot"));
    while (kill_pressed()) { sleep_mode(); }
    _delay_ms(200);
    startup();                              /* full POST again */
}

/*==============================================================
  20. SETUP + MAIN LOOP
==============================================================*/

void setup(void)
{
    cli();
    gpio_init();
    timers_init();
    twi_init();
    set_sleep_mode(SLEEP_MODE_IDLE);
    sei();

    startup();
}

void loop(void)
{
    uint32_t t = now_ms();
    uint8_t eco = (g_state == ST_NORMAL && !g_fault);

    if (kill_pressed()) { kill_mode(); return; }

    /* ---- sensing (rates follow the doc: US 100-200 ms, DHT/gas 2-5 s) ---- */
    if ((t - t_mpu) >= T_MPU_MS) { t_mpu = t; task_motion(t); }

    if ((t - t_us) >= (eco ? T_US_ECO : T_US_ACTIVE)) { t_us = t; task_us(); }

    {
        uint16_t gp = (g_eff == 9) ? T_GAS_FAST : (eco ? T_GAS_ECO : T_GAS_ACTIVE);
        if ((t - t_gas) >= gp) { t_gas = t; task_gas(); }
    }

    if ((t - t_dht) >= (eco ? T_DHT_ECO : T_DHT_ACTIVE)) { t_dht = t; task_dht(); }

    if ((t - t_bat) >= T_BAT_MS) { t_bat = t; g_vbat10 = vbat_read10(); }

    if ((t - t_trend) >= T_TREND_MS)
    {
        t_trend = t;
        g_trend = (int8_t)(g_temp - g_trend_prev);   /* 30 s trend */
        g_trend_prev = g_temp;
    }

    /* ---- decision + response ---- */
    if ((t - t_dec) >= T_DEC_MS) { t_dec = t; decide(t); actuate(t); }

    /* ---- user interface ---- */
    if ((t - t_ui)  >= T_UI_MS)  { t_ui = t;  ui_outputs(t); }
    if ((t - t_lcd) >= T_LCD_MS) { t_lcd = t; lcd_refresh(t); backlight_service(t); }

    servo_service(t);

    /* ---- power saving: sleep until next 1 ms tick ---- */
    sleep_mode();
}
