/*  Li-ion charger / discharger  -  ATmega328P @ 16 MHz
 *  ONE source file for both builds, selected with BUILD_SIM below:
 *
 *  BUILD_SIM = 0 : real PCB  (CURRENT SETTING - set to 1 for Proteus)
 *     - slow integrator (KI_DIV 64, DUTY_UP_MAX 8), V_MIN 2500 mV, VIN 11600 mV (12 V - D1)
 *     - 500 ms settle before ACS712 calibration, NTC every pass, watchdog ON (1 s)
 *     - I2C at 100 kHz, periodic non-blocking LCD DDRAM self-heal against EMI
 *  BUILD_SIM = 1 : Proteus simulation
 *     - fast integrator (KI_DIV 16, DUTY_UP_MAX 16), V_MIN 2000 mV, VIN 12000 mV
 *     - short boot delays, NTC sampled every 10th control pass, no watchdog
 *     - I2C at 100 kHz (LCD_SAFE 1) or 200 kHz (LCD_SAFE 0), RSIM (0.15 ohm)
 *
 *  Power stage : P-MOSFET buck (IRF9540 on the PCB, IRF5305 in Proteus) driven by BC337 from
 *                PB1 (OC1A).  PB1 HIGH => MOSFET ON,  PB1 LOW => MOSFET OFF
 *  Sensors     : V_SENSE (ADC2) divider 22k/10k, I_SENSE (ADC1) ACS712-05B, NTC_ADC (ADC0)
 *  Discharge   : PB2 (OC1B, 20 kHz PWM) -> Q3 (IRLZ44N) -> R5 (5 ohm / 5 W)
 *                Regulates average discharge current to Iset (up to Vbat / R_total max).
 *  LCD         : PCF8574 -> LM016L: P0=RS, P1=RW(0), P2=E, P3=BL, P4..P7=D4..D7,
 *                auto-detects 0x27 (0x4E) / 0x3F (0x7E). Non-blocking.
 *
 *  Adjustable CC charge & discharge current (100..1000 mA, 50 mA steps, stored in EEPROM):
 *    BTN3 short (on press) .......... ALWAYS stop everything / clear fault / leave SET (saves)
 *    BTN3 held >= 1 s in IDLE/FULL/DONE -> SET mode
 *    SET mode: BTN1 = +50 mA, BTN2 = -50 mA (hold = auto-repeat with acceleration),
 *              BTN3 = save & exit, 10 s without a key = save & exit
 *    While charging (LIVE_ADJUST 1):    hold BTN1 >= 0.6 s = +, hold BTN2 >= 0.6 s = -,
 *                                       short BTN1 (released before 0.6 s) = stop charging
 *    While discharging (LIVE_ADJUST 1): hold BTN1 >= 0.6 s = +, hold BTN2 >= 0.6 s = -,
 *                                       short BTN2 (released before 0.6 s) = stop discharging
 *
 *  Build: avr-gcc -mmcu=atmega328p -Os -DF_CPU=16000000UL main_final.c -o main.elf -lm
 *         avr-objcopy -O ihex -R .eeprom main.elf main.hex
 */
#define BUILD_SIM        0        /* 0 = real PCB, 1 = Proteus simulation               */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ================= USER CONFIG ================= */
#if BUILD_SIM
#define USE_WDT          0        /* no watchdog in the simulation                      */
#define VIN_MV           12000    /* buck input in the Proteus schematic (+12V)         */
#define DUTY_MAX_PCT     45       /* hard buck duty clamp (simulation)                  */
#define V_MIN_MV         2000     /* simulation: lets you test PRE with BT = 2.5 V      */
#define KI_DIV           16       /* fast integrator                                    */
#define DUTY_UP_MAX      16       /* max duty increase per 20 ms (1/16 count)           */
#define SIM_SETTLE_MS    100      /* boot settle before ACS712 calibration              */
#define CAL_GAP_MS       0        /* pause between the 8 calibration samples            */
#define SENSOR_ERR_MS    1000     /* how long "I SENSOR ERR" stays at boot              */
#define LCD_BOOT_MS      20       /* LCD power-up wait                                  */
#define LCD_REFRESH_MS   100      /* how often the text buffer is rebuilt               */
#define TWI_TWBR         32       /* 200 kHz. If the LCD shows garbage set 72 (100 kHz) */
#define NTC_DIV          10       /* NTC read every Nth control pass                    */
#else
#define USE_WDT          1        /* watchdog ON on the real hardware                   */
#define VIN_MV           11600    /* buck input: 12 V minus the D1 drop                 */
#define DUTY_MAX_PCT     65       /* extra headroom for real wiring/holder drops        */
#define V_MIN_MV         2500     /* below this: no battery / protected / damaged       */
#define KI_DIV           64       /* integrator gain divider (bigger = slower)          */
#define DUTY_UP_MAX      8        /* max duty increase per 20 ms (1/16 count)           */
#define SIM_SETTLE_MS    500      /* let the 5 V rail and the sensor settle             */
#define CAL_GAP_MS       20
#define SENSOR_ERR_MS    1500
#define LCD_BOOT_MS      50
#define LCD_REFRESH_MS   250
#define TWI_TWBR         72       /* 100 kHz at 16 MHz                                  */
#define NTC_DIV          1        /* NTC read every control pass                        */
#endif

/* LCD bus mode.
 *   LCD_SAFE 1 : every byte is its own I2C transaction, always 100 kHz. Slowest but the most
 *                tolerant (a PCF8574 is only specified for 100 kHz; this is the same bus
 *                style as the first driver that worked in Proteus).  <-- default
 *   LCD_SAFE 0 : one burst per character at TWI_TWBR (200 kHz in the simulation).          */
#define LCD_SAFE         1
#if LCD_SAFE
#undef  TWI_TWBR
#define TWI_TWBR         72
#endif

#define PWM_TOP          799      /* 16MHz/(799+1) = 20 kHz Timer1 PWM frequency        */

#define V_CV_MV          4200     /* constant-voltage setpoint                          */
#define V_OVP_MV         4300     /* over-voltage fault                                 */
#define V_PRECHG_MV      3000     /* below this: pre-charge current                     */
#define V_CUTOFF_MV      3000     /* discharge cut-off                                  */
#define I_CHG_MA         500      /* DEFAULT setpoint (first boot / invalid EEPROM)     */
#define I_CC_MIN_MA      100      /* adjustable current setpoint range                  */
#define I_CC_MAX_MA      1000
#define I_CC_STEP_MA     50
#define I_PRECHG_MA      100      /* pre-charge current (never above the setpoint)      */
#define I_TERM_MIN_MA    50       /* end of charge: max(I_TERM_MIN_MA, setpoint/DIV)    */
#define I_TERM_DIV       5        /*   -> 100 mA at the default 500 mA (as before)      */
#define I_TRIP_MA        1500     /* over-current fault (>= 1.5 x I_CC_MAX_MA)          */
#define OC_DEBOUNCE      5        /* consecutive 20 ms samples above the trip           */
#define SIGN_FAULT_MA    150      /* negative current beyond this while charging        */
#define SIGN_DEBOUNCE    10       /*   => current sensor wired/signed backwards         */
#define CHG_TIMEOUT_MS   (4UL*3600UL*1000UL)

#define T_CHG_MIN_dC     0        /* 0.1 degC units                                     */
#define T_CHG_MAX_dC     450
#define T_DIS_MAX_dC     600

/* Charging current must read POSITIVE (IP+ = battery side, IP- = buck side).
 * If the LCD shows a negative current while charging (or "CHECK I SIGN" appears),
 * change CURRENT_SIGN to (+1).                                                        */
#define CURRENT_SIGN     (-1)

#define NTC_R_FIXED      10000.0f /* R6                                                 */
#define NTC_R25          20000.0f /* resistance of YOUR NTC at 25 C (check the part)    */
#define NTC_BETA         3950.0f  /* beta of YOUR NTC (check the datasheet)             */

#define KV               5        /* mA of "error" per mV of voltage error              */
#define DUTY_DOWN_MAX    64       /* max buck duty decrease per 20 ms (reacts faster)   */

#define DIS_KI_DIV       2        /* discharge PWM integrator divider (5-ohm load)      */
#define DIS_UP_MAX       256      /* max discharge duty rise per 20 ms (~1 s full ramp) */
#define DIS_DOWN_MAX     512      /* max discharge duty fall per 20 ms                  */

#define LIVE_ADJUST      1        /* 1 = long-press BTN1/BTN2 adjusts current live in
                                     charge/discharge (short stop key acts on RELEASE).
                                     0 = stop keys act on press, no live adjust         */
#define SET_HOLD_MS      1000     /* BTN3 hold time to enter SET mode                   */
#define SET_TIMEOUT_MS   10000UL  /* SET mode auto save & exit                          */
#define SET_RPT_MS       500      /* SET mode: hold time before auto-repeat starts      */
#define LIVE_HOLD_MS     600      /* charge/disch: long-press threshold for BTN1/BTN2   */

#define EE_ADDR_ISET     ((uint8_t *)0x10)  /* [0] = setpoint/50 mA, [1] = inverted copy */

#define LCD_ADDR_PCF8574   0x4E   /* PCF8574  A0=A1=A2=1 -> 7-bit 0x27 (write byte 0x4E)  */
#define LCD_ADDR_PCF8574A  0x7E   /* PCF8574A A0=A1=A2=1 -> 7-bit 0x3F (write byte 0x7E)  */
/* =============================================== */

#if I_TRIP_MA < (I_CC_MAX_MA * 3 / 2)
#error "I_TRIP_MA must stay at least 50 % above I_CC_MAX_MA"
#endif
#if I_PRECHG_MA > I_CC_MIN_MA
#error "I_PRECHG_MA must not exceed I_CC_MIN_MA"
#endif
#if I_TERM_MIN_MA >= I_CC_MIN_MA
#error "termination current must stay below the minimum setpoint"
#endif
#if (I_CC_MAX_MA / I_CC_STEP_MA) > 254
#error "setpoint does not fit the one-byte EEPROM format"
#endif

#if USE_WDT
#include <avr/wdt.h>
#endif

/* ---- pins ---- */
#define BUZZ_ON()   (PORTB |=  (1<<PB0))
#define BUZZ_OFF()  (PORTB &= ~(1<<PB0))
#define BUZZ_TGL()  (PORTB ^=  (1<<PB0))

#define ADC_CH_NTC 0
#define ADC_CH_I   1
#define ADC_CH_V   2

#define DUTY_MAX_COUNTS ((uint16_t)(((uint32_t)(PWM_TOP+1)*DUTY_MAX_PCT)/100))

/* ================= TIMEBASE (1 ms) ================= */
static volatile uint32_t ms_ticks;
ISR(TIMER0_COMPA_vect) { ms_ticks++; }
static uint32_t millis(void){ uint32_t t; cli(); t = ms_ticks; sei(); return t; }

static void timer0_init(void)
{
    TCCR0A = (1<<WGM01);                 /* CTC */
    TCCR0B = (1<<CS01)|(1<<CS00);        /* /64 */
    OCR0A  = 249;                        /* 16M/64/250 = 1 kHz */
    TIMSK0 = (1<<OCIE0A);
}

/* ================= TIMER1 20 kHz PWM (OC1A = Buck PB1, OC1B = Discharge PB2) =================
 * PB1 HIGH => BC337 ON => P-MOSFET ON.   PB2 HIGH => IRLZ44N (Q3) ON.
 */
static void pwm_init(void)
{
    DDRB  |= (1<<PB1) | (1<<PB2);
    PORTB &= ~((1<<PB1) | (1<<PB2));
    ICR1   = PWM_TOP;
    OCR1A  = 0;
    OCR1B  = 0;
    TCCR1A = (1<<WGM11);
    TCCR1B = (1<<WGM13)|(1<<WGM12)|(1<<CS10);   /* mode 14, no prescaler */
}

static void pwm_set(uint16_t d)
{
    if (d > DUTY_MAX_COUNTS) d = DUTY_MAX_COUNTS;
    if (d == 0) {
        TCCR1A &= ~(1<<COM1A1);          /* disconnect OC1A */
        PORTB  &= ~(1<<PB1);             /* PB1 LOW -> buck MOSFET OFF */
    } else {
        OCR1A = d;
        TCCR1A |= (1<<COM1A1);
    }
}

static void disch_set(uint16_t d)
{
    if (d == 0) {
        TCCR1A &= ~(1<<COM1B1);          /* disconnect OC1B */
        PORTB  &= ~(1<<PB2);             /* PB2 LOW -> Q3 OFF */
    } else if (d >= PWM_TOP) {
        TCCR1A &= ~(1<<COM1B1);          /* 100 % DC ON */
        PORTB  |= (1<<PB2);
    } else {
        OCR1B = d;
        TCCR1A |= (1<<COM1B1);
    }
}

/* ================= ADC ================= */
static void adc_init(void)
{
    ADMUX  = (1<<REFS0);                                 /* AVcc reference */
    ADCSRA = (1<<ADEN)|(1<<ADPS2)|(1<<ADPS1)|(1<<ADPS0); /* /128 = 125 kHz */
    DIDR0  = 0x07;
}

/* returns sum of 16 conversions (0..16368) */
static uint16_t adc_sum16(uint8_t ch)
{
    uint16_t s = 0;
    ADMUX = (1<<REFS0) | (ch & 0x0F);
    _delay_us(20);
    ADCSRA |= (1<<ADSC); while (ADCSRA & (1<<ADSC));   /* dummy */
    for (uint8_t i = 0; i < 16; i++) {
        ADCSRA |= (1<<ADSC);
        while (ADCSRA & (1<<ADSC));
        s += ADC;
    }
    return s;
}

/* ================= I2C LCD (burst + differential, non-blocking) ================= */
#define LCD_RS 0x01
#define LCD_RW 0x02
#define LCD_EN 0x04
#define LCD_BL 0x08

static uint8_t lcd_addr = LCD_ADDR_PCF8574;   /* auto-detected at boot (0x4E or 0x7E) */
static uint8_t lcd_ok;                         /* 1 = an I2C LCD backpack answered        */

static uint8_t twi_wait(void)
{
    uint16_t t = 20000;
    while (!(TWCR & (1<<TWINT))) {
        if (!--t) { TWCR = 0; return 0; }             /* release TWI if bus glitches */
    }
    return 1;
}

/* address probe: START + SLA+W, returns 1 if the device ACKs */
static uint8_t twi_probe(uint8_t addr)
{
    uint8_t ok = 0;
    TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
    if (twi_wait()) {
        TWDR = addr;
        TWCR = (1<<TWINT)|(1<<TWEN);
        if (twi_wait() && (TWSR & 0xF8) == 0x18) ok = 1;   /* 0x18 = SLA+W sent, ACK received */
        TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN);
        uint8_t t = 255;
        while ((TWCR & (1<<TWSTO)) && --t);
    }
    return ok;
}

#if LCD_SAFE
/* every byte = START, address, byte, STOP (returns 0 on a bus time-out) */
static uint8_t twi_burst(const uint8_t *buf, uint8_t n)
{
    for (uint8_t i = 0; i < n; i++) {
        TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
        if (!twi_wait()) return 0;
        TWDR = lcd_addr;
        TWCR = (1<<TWINT)|(1<<TWEN);
        if (!twi_wait()) return 0;
        TWDR = buf[i];
        TWCR = (1<<TWINT)|(1<<TWEN);
        if (!twi_wait()) return 0;
        TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN);
        uint8_t t = 255;
        while ((TWCR & (1<<TWSTO)) && --t);
    }
    return 1;
}
#else
/* one I2C transaction: START, address, n data bytes, STOP (returns 0 on a bus time-out) */
static uint8_t twi_burst(const uint8_t *buf, uint8_t n)
{
    TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
    if (!twi_wait()) return 0;
    TWDR = lcd_addr;
    TWCR = (1<<TWINT)|(1<<TWEN);
    if (!twi_wait()) return 0;
    for (uint8_t i = 0; i < n; i++) {
        TWDR = buf[i];
        TWCR = (1<<TWINT)|(1<<TWEN);
        if (!twi_wait()) return 0;
    }
    TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN);
    uint8_t t = 255;                                  /* let the STOP finish (<= ~95 us) */
    while ((TWCR & (1<<TWSTO)) && --t);
    return 1;
}
#endif

/* append the 6 expander bytes of one LCD byte (two nibbles); returns 6 */
static uint8_t lcd_put(uint8_t *p, uint8_t b, uint8_t rs)
{
    uint8_t base = LCD_BL | (rs ? LCD_RS : 0);
    uint8_t hi = (uint8_t)((b & 0xF0) | base);
    uint8_t lo = (uint8_t)((uint8_t)(b << 4) | base);
    p[0] = hi; p[1] = hi | LCD_EN; p[2] = hi;
    p[3] = lo; p[4] = lo | LCD_EN; p[5] = lo;
    return 6;
}

static void lcd_nibble(uint8_t n)                 /* init sequence only */
{
    uint8_t d = (n & 0xF0) | LCD_BL;
    uint8_t b[3] = { d, (uint8_t)(d | LCD_EN), d };
    twi_burst(b, 3);
}

static void lcd_cmd(uint8_t c)                    /* blocking, init/clear only */
{
    uint8_t b[6];
    lcd_put(b, c, 0);
    twi_burst(b, 6);
    if (c <= 0x03) _delay_ms(2); else _delay_us(50);
}

static char   lcd_tgt[32], lcd_cur[32];           /* wanted text / text on the LCD */
static int8_t lcd_pos = -1;                       /* LCD cursor index, -1 = unknown */
static uint8_t lcd_scan;

static void lcd_init(void)
{
    PORTC |= (1<<PC4) | (1<<PC5);        /* internal pull-ups (backpack normally has its own) */
    TWSR = 0;
    TWBR = TWI_TWBR;
    _delay_ms(LCD_BOOT_MS);

    lcd_ok = 0;
    if      (twi_probe(LCD_ADDR_PCF8574))  lcd_addr = LCD_ADDR_PCF8574;
    else if (twi_probe(LCD_ADDR_PCF8574A)) lcd_addr = LCD_ADDR_PCF8574A;
    else return;                         /* nobody answers: charger keeps running, boot retries */
    lcd_ok = 1;

    lcd_nibble(0x30); _delay_ms(5);
    lcd_nibble(0x30); _delay_us(150);
    lcd_nibble(0x30); _delay_us(150);
    lcd_nibble(0x20); _delay_us(150);

    lcd_cmd(0x28);                       /* 4-bit, 2 lines, 5x8 */
    lcd_cmd(0x0C);                       /* display on, cursor off */
    lcd_cmd(0x06);                       /* increment, no shift */
    lcd_cmd(0x01);                       /* clear */

    memset(lcd_tgt, ' ', sizeof lcd_tgt);
    memset(lcd_cur, ' ', sizeof lcd_cur);
    lcd_pos = 0;
    lcd_scan = 0;
}

static void lcd_set(uint8_t row, const char *s)   /* only fills the target buffer */
{
    char *t = lcd_tgt + (row ? 16 : 0);
    uint8_t i = 0;
    while (i < 16 && s[i]) { t[i] = s[i]; i++; }
    while (i < 16)         { t[i++] = ' '; }
}

/* sends ONE changed character (plus a cursor move when needed). returns 1 if it sent */
static uint8_t lcd_service(void)
{
    if (!lcd_ok) return 0;
    for (uint8_t n = 0; n < 32; n++) {
        uint8_t i = (uint8_t)((lcd_scan + n) & 31);
        if (lcd_tgt[i] == lcd_cur[i]) continue;

        uint8_t buf[12], k = 0;
        if (lcd_pos != (int8_t)i) {
            uint8_t addr = (uint8_t)(0x80 | ((i & 16) ? 0x40 : 0x00) | (i & 15));
            k += lcd_put(buf + k, addr, 0);
        }
        k += lcd_put(buf + k, (uint8_t)lcd_tgt[i], 1);
        if (!twi_burst(buf, k)) { lcd_ok = 0; return 0; }   /* bus error: re-init in <= 1 s */

        lcd_cur[i] = lcd_tgt[i];
        lcd_pos    = ((i & 15) == 15) ? -1 : (int8_t)(i + 1);
        lcd_scan   = (uint8_t)((i + 1) & 31);
        return 1;
    }
    return 0;
}

static void lcd_flush(void) { while (lcd_service()); }   /* boot messages only */

/* ================= BUZZER (active buzzer, non-blocking) ================= */
static uint8_t  beeps_left, beep_on, alarm_on;
static uint32_t beep_t;
static void beep(uint8_t n){ beeps_left = n; }
static void beep_service(uint32_t now)
{
    if (alarm_on) { if (now - beep_t >= 250) { beep_t = now; BUZZ_TGL(); } return; }
    if (beep_on) { if (now - beep_t >= 100) { BUZZ_OFF(); beep_on = 0; beep_t = now; } }
    else if (beeps_left && now - beep_t >= 100) { BUZZ_ON(); beep_on = 1; beeps_left--; beep_t = now; }
}

/* ================= BUTTONS ================= */
static uint8_t  btn_down;                /* debounced level, bit0..2 = BTN1..BTN3      */
static uint8_t  btn_rel;                 /* release events of the last call            */
static uint16_t btn_hold[3];             /* 10 ms ticks held (kept after release)      */

static uint8_t button_events(void)       /* call every 10 ms; returns new presses */
{
    static uint8_t stable, last, cnt;
    uint8_t raw = 0;
    if (!(PIND & (1<<PD2))) raw |= 1;
    if (!(PIND & (1<<PD3))) raw |= 2;
    if (!(PIND & (1<<PD4))) raw |= 4;
    uint8_t ev = 0;
    btn_rel = 0;
    if (raw != last) { last = raw; cnt = 0; }
    else if (cnt < 3) { if (++cnt == 3) { ev = raw & ~stable; btn_rel = stable & ~raw; stable = raw; } }

    btn_down = stable;
    for (uint8_t b = 0; b < 3; b++) {
        if (ev & (1 << b))          btn_hold[b] = 0;
        else if (stable & (1 << b)) { if (btn_hold[b] < 60000) btn_hold[b]++; }
    }
    return ev;
}

/* auto-repeat with acceleration: first step after 'first' ticks, then every 250 ms
   for 1.5 s, then every 100 ms                                                     */
static uint8_t rpt_due(uint16_t h, uint16_t first)
{
    if (h < first) return 0;
    uint16_t t = h - first;
    if (t < 150) return (t % 25) == 0;
    return (t % 10) == 0;
}

/* ================= MEASUREMENTS ================= */
typedef struct { uint16_t v_mV; int16_t i_mA; int16_t t_dC; uint8_t t_ok; } meas_t;
static uint16_t i_zero_sum = 8192;       /* ACS712 2.5 V offset (calibrated at boot) */
static uint8_t  cal_ok;

static int16_t ntc_temp_dC(uint16_t sum, uint8_t *ok)
{
    float adc = sum / 16.0f;
    if (adc < 5.0f || adc > 1018.0f) { *ok = 0; return 0; }
    float r = NTC_R_FIXED * (1023.0f - adc) / adc;      /* NTC on top, R6 to GND */
    float t = 1.0f / (1.0f/298.15f + logf(r / NTC_R25) / NTC_BETA) - 273.15f;
    *ok = 1;
    return (int16_t)(t * 10.0f);
}

static void measure(meas_t *m)
{
    static uint8_t ntc_div;
    uint16_t sv = adc_sum16(ADC_CH_V);
    uint16_t si = adc_sum16(ADC_CH_I);

    m->v_mV = (uint16_t)(((uint32_t)sv * 125UL) / 128UL);          /* x3.2 divider, 5 V ref */
    int32_t d = (int32_t)si - (int32_t)i_zero_sum;                 /* 185 mV/A */
    m->i_mA = (int16_t)(CURRENT_SIGN * ((d * 125000L) / 75776L));

    if (ntc_div == 0) {                                  /* temperature: every NTC_DIV pass */
        uint16_t sn = adc_sum16(ADC_CH_NTC);
        m->t_dC = ntc_temp_dC(sn, &m->t_ok);
    }
    if (++ntc_div >= NTC_DIV) ntc_div = 0;
}

/* ================= CURRENT SETPOINT + EEPROM ================= */
static uint16_t i_set_mA = I_CHG_MA;     /* active charge & discharge setpoint         */
static uint16_t i_saved_mA;              /* value currently stored in the EEPROM       */
static uint8_t  ee_job, ee_val;          /* non-blocking EEPROM writer                 */

static uint16_t iset_load(void)
{
    uint8_t v = eeprom_read_byte(EE_ADDR_ISET);
    uint8_t n = eeprom_read_byte(EE_ADDR_ISET + 1);
    uint8_t inv = (uint8_t)~v;
    uint16_t mA = (uint16_t)v * I_CC_STEP_MA;
    if (inv != n || mA < I_CC_MIN_MA || mA > I_CC_MAX_MA)
        return I_CHG_MA;                 /* first boot (0xFF/0xFF) or corrupted */
    return mA;
}

static void iset_save_request(void)      /* writes only if the value really changed */
{
    if (i_set_mA == i_saved_mA) return;
    i_saved_mA = i_set_mA;
    ee_val = (uint8_t)(i_set_mA / I_CC_STEP_MA);
    ee_job = 3;                          /* bit0: value byte, bit1: inverted copy */
}

static void ee_service(void)             /* one byte per call, only when EEPROM is idle */
{
    if (!ee_job || !eeprom_is_ready()) return;
    if (ee_job & 1) { eeprom_update_byte(EE_ADDR_ISET, ee_val);                 ee_job &= (uint8_t)~1; }
    else            { eeprom_update_byte(EE_ADDR_ISET + 1, (uint8_t)~ee_val);   ee_job = 0; }
}

static uint16_t i_pre_mA(void)  { return (I_PRECHG_MA < i_set_mA) ? I_PRECHG_MA : i_set_mA; }
static uint16_t i_term_mA(void)
{
    uint16_t t = i_set_mA / I_TERM_DIV;
    return (t < I_TERM_MIN_MA) ? I_TERM_MIN_MA : t;
}

/* ================= STATE MACHINE ================= */
typedef enum { ST_IDLE, ST_PRE, ST_CC, ST_CV, ST_FULL, ST_DISCH, ST_DONE, ST_FAULT, ST_SET } state_t;
static const char *const st_name[] = { "IDLE","PRE ","CC  ","CV  ","FULL","DISC","DONE","FALT","SET " };
#define IS_CHG(s) ((s) == ST_PRE || (s) == ST_CC || (s) == ST_CV)

static state_t     state = ST_IDLE;
static const char *fault_msg = "";
static char        fault_buf[17];
static int32_t     duty_fp;              /* active PWM duty in 1/16 count */
static int32_t     ierr;                 /* integrator remainder */
static uint32_t    chg_acc;              /* mA x 100 ms */
static uint32_t    mode_start, term_start, low_start;
static uint8_t     term_run, low_run, oc_cnt, neg_cnt;
static uint8_t     lcd_force;            /* rebuild the LCD text right away */
static uint32_t    set_t;                /* last key activity in SET mode */

static void stop_all(void){ pwm_set(0); disch_set(0); duty_fp = 0; ierr = 0; }
static void enter_fault(const char *msg)
{ stop_all(); state = ST_FAULT; fault_msg = msg; alarm_on = 1; lcd_force = 1; }

static void iset_step(int8_t dir)        /* +/- one step, clamped to the range */
{
    int16_t v = (int16_t)i_set_mA + dir * I_CC_STEP_MA;
    if (v < I_CC_MIN_MA) v = I_CC_MIN_MA;
    if (v > I_CC_MAX_MA) v = I_CC_MAX_MA;
    i_set_mA = (uint16_t)v;
    lcd_force = 1;
}

static void set_adjust(int8_t dir, uint32_t now) { iset_step(dir); set_t = now; }

static void start_charge(const meas_t *m, uint32_t now)
{
    if (!cal_ok)                          { enter_fault("I SENSOR ERR");  return; }
    if (!m->t_ok)                         { enter_fault("NTC FAULT");     return; }
    if (m->v_mV < V_MIN_MV)               { enter_fault("NO BATTERY");    return; }
    if (m->v_mV >= V_OVP_MV)              { enter_fault("OVER VOLTAGE");  return; }
    if (m->t_dC < T_CHG_MIN_dC || m->t_dC > T_CHG_MAX_dC) { enter_fault("TEMP RANGE"); return; }
    disch_set(0);
    chg_acc = 0; mode_start = now; term_run = 0; oc_cnt = 0; neg_cnt = 0; ierr = 0;
    /* start a little BELOW Vbat/Vin so the current begins at zero and ramps up */
    duty_fp = (int32_t)16 * (PWM_TOP + 1) * m->v_mV / VIN_MV * 85 / 100;
    state = (m->v_mV < V_PRECHG_MV) ? ST_PRE : ST_CC;
    beep(1);
}

static void start_discharge(const meas_t *m, uint32_t now)
{
    if (!cal_ok)                   { enter_fault("I SENSOR ERR"); return; }
    if (!m->t_ok)                  { enter_fault("NTC FAULT");    return; }
    if (m->v_mV <= V_CUTOFF_MV)    { beep(3); return; }         /* battery already empty */
    pwm_set(0);
    chg_acc = 0; mode_start = now; low_run = 0; ierr = 0;
    /* start gently below the 5-ohm duty estimate and let the loop settle to i_set_mA */
    int32_t imax_est = (m->v_mV > 500) ? (m->v_mV / 5) : 500;
    duty_fp = (int32_t)8 * PWM_TOP * i_set_mA / imax_est;
    if (duty_fp > (int32_t)PWM_TOP * 12) duty_fp = (int32_t)PWM_TOP * 12;
    disch_set((uint16_t)(duty_fp >> 4));
    state = ST_DISCH;
    beep(1);
}

static void charge_step(const meas_t *m, uint32_t now)
{
    if (m->v_mV >= V_OVP_MV)                    { enter_fault("OVER VOLTAGE");  return; }

    /* over-current: must persist OC_DEBOUNCE samples; LCD shows the value */
    if (abs(m->i_mA) > I_TRIP_MA) {
        if (++oc_cnt >= OC_DEBOUNCE) {
            snprintf(fault_buf, sizeof fault_buf, "OC %+dmA", m->i_mA);
            enter_fault(fault_buf);
            return;
        }
    } else oc_cnt = 0;

    /* an asynchronous buck cannot push current out of the battery: a clearly
       negative reading while charging means the sensor sign / wiring is wrong */
    if (m->i_mA < -SIGN_FAULT_MA) {
        if (++neg_cnt >= SIGN_DEBOUNCE) { enter_fault("CHECK I SIGN"); return; }
    } else neg_cnt = 0;

    if (m->v_mV < V_MIN_MV)                     { enter_fault("NO BATTERY");    return; }
    if (!m->t_ok)                               { enter_fault("NTC FAULT");     return; }
    if (m->t_dC > T_CHG_MAX_dC || m->t_dC < T_CHG_MIN_dC) { enter_fault("TEMP RANGE"); return; }
    if (now - mode_start > CHG_TIMEOUT_MS)      { enter_fault("CHG TIMEOUT");   return; }

    /* the setpoint may change at any time (live adjust): the slew-limited
       integrator below turns a setpoint step into a smooth current ramp        */
    int32_t iset = (m->v_mV < V_PRECHG_MV) ? (int32_t)i_pre_mA() : (int32_t)i_set_mA;
    int32_t eI = iset - m->i_mA;
    int32_t eV = ((int32_t)V_CV_MV - (int32_t)m->v_mV) * KV;
    int32_t e  = (eI < eV) ? eI : eV;           /* most restrictive loop wins */

    /* integrator with remainder (no dead zone) and asymmetric slew limit */
    ierr += e;
    int32_t step = ierr / KI_DIV;
    ierr -= step * KI_DIV;
    if (step >  DUTY_UP_MAX)   step =  DUTY_UP_MAX;
    if (step < -DUTY_DOWN_MAX) step = -DUTY_DOWN_MAX;
    duty_fp += step;

    if (duty_fp < 0) duty_fp = 0;
    if (duty_fp > (int32_t)DUTY_MAX_COUNTS * 16) duty_fp = (int32_t)DUTY_MAX_COUNTS * 16;
    pwm_set((uint16_t)(duty_fp >> 4));

    state_t prev = state;
    if (m->v_mV < V_PRECHG_MV) state = ST_PRE;
    else                       state = (eV < eI) ? ST_CV : ST_CC;
    if (state != prev) lcd_force = 1;

    /* end of charge: in CV and current below threshold for 5 s */
    if (state == ST_CV && m->i_mA < (int16_t)i_term_mA()) {
        if (!term_run) { term_run = 1; term_start = now; }
        else if (now - term_start > 5000) { stop_all(); state = ST_FULL; beep(3); lcd_force = 1; }
    } else term_run = 0;
}

static void discharge_step(const meas_t *m, uint32_t now)
{
    if (!m->t_ok)                          { enter_fault("NTC FAULT");    return; }
    if (m->t_dC > T_DIS_MAX_dC)            { enter_fault("OVER TEMP");    return; }
    if (abs(m->i_mA) > I_TRIP_MA + 500)    { enter_fault("OVER CURRENT"); return; }

    if (m->v_mV <= V_CUTOFF_MV) {          /* 1 s debounce on cut-off */
        if (!low_run) { low_run = 1; low_start = now; }
        else if (now - low_start > 1000) { stop_all(); state = ST_DONE; beep(3); lcd_force = 1; return; }
    } else low_run = 0;

    /* regulate average discharge current to i_set_mA via OC1B (PB2) 20 kHz PWM;
       clamps cleanly at 100 % ON (anti-windup) if Vbat / R5 < i_set_mA         */
    int32_t idis = abs(m->i_mA);
    int32_t e    = (int32_t)i_set_mA - idis;
    ierr += e;
    int32_t step = ierr / DIS_KI_DIV;
    ierr -= step * DIS_KI_DIV;
    if (step >  DIS_UP_MAX)   step =  DIS_UP_MAX;
    if (step < -DIS_DOWN_MAX) step = -DIS_DOWN_MAX;
    duty_fp += step;

    if (duty_fp < 0) { duty_fp = 0; ierr = 0; }
    if (duty_fp > (int32_t)PWM_TOP * 16) { duty_fp = (int32_t)PWM_TOP * 16; ierr = 0; }
    disch_set((uint16_t)(duty_fp >> 4));
}

/* ================= LEDs ================= */
static void leds_update(uint32_t now)
{
    uint8_t blink = (now >> 9) & 1, r = 0, g = 0, b = 0;
    switch (state) {
        case ST_PRE: case ST_CC: g = blink; break;
        case ST_CV: case ST_FULL: g = 1;    break;
        case ST_DISCH: b = 1;               break;
        case ST_DONE:  b = blink;           break;
        case ST_FAULT: r = 1;               break;
        case ST_SET:   g = blink; b = !blink; break;   /* green/blue alternate */
        default: break;
    }
    PORTD = (PORTD & ~((1<<PD5)|(1<<PD6)|(1<<PD7))) | (r<<PD5) | (g<<PD6) | (b<<PD7);
}

/* ================= LCD page (only builds the text; lcd_service sends it) =================
 *  "CC   4.123V 25C "   line 1 unchanged in every state
 *  " 498/ 500mA 1234"   IDLE/PRE/CC/CV/DISC : measured mA / set mA, mAh
 *  "Iset  500mA  +/-"   SET mode
 *  "I   +0mA 1234mAh"   FULL/DONE : final capacity with mAh unit
 */
static void lcd_update(const meas_t *m)
{
    char l1[20], l2[20];
    snprintf(l1, sizeof l1, "%s %u.%03uV %2dC", st_name[state],
             m->v_mV / 1000, m->v_mV % 1000, m->t_ok ? m->t_dC / 10 : 0);
    if (state == ST_FAULT)
        snprintf(l2, sizeof l2, "%s", fault_msg);
    else if (state == ST_SET)
        snprintf(l2, sizeof l2, "Iset %4umA  +/-", (unsigned)i_set_mA);
    else if (state == ST_DISCH)
        snprintf(l2, sizeof l2, "%4d/%4umA %4u", abs(m->i_mA), (unsigned)i_set_mA,
                 (unsigned)(chg_acc / 36000UL));
    else if (state == ST_IDLE || IS_CHG(state))
        snprintf(l2, sizeof l2, "%4d/%4umA %4u", m->i_mA, (unsigned)i_set_mA,
                 (unsigned)(chg_acc / 36000UL));
    else
        snprintf(l2, sizeof l2, "I%+5dmA %4umAh", m->i_mA, (unsigned)(chg_acc / 36000UL));
    lcd_set(0, l1);
    lcd_set(1, l2);

#if !BUILD_SIM
    static uint8_t heal;
    if (++heal >= 20) {                     /* quiet DDRAM self-heal against buck EMI */
        heal = 0;
        memset(lcd_cur, 0, sizeof lcd_cur);
        lcd_pos = -1;
    }
#endif
}

/* ================= MAIN ================= */
int main(void)
{
#if USE_WDT
    MCUSR = 0;
    wdt_disable();                           /* clear a watchdog left from a previous reset */
#endif
    DDRB |= (1<<PB0)|(1<<PB2);               /* BUZZ, DISCH */
    DDRD |= (1<<PD5)|(1<<PD6)|(1<<PD7);      /* LEDs */
    PORTD |= (1<<PD2)|(1<<PD3)|(1<<PD4);     /* button pull-ups */

    timer0_init(); pwm_init(); adc_init();
    sei();
    stop_all();

    i_set_mA   = iset_load();                /* EEPROM setpoint or 500 mA default */
    i_saved_mA = i_set_mA;

    lcd_init();
    lcd_set(0, "Li-ion Charger");
    lcd_set(1, "Calibrating...");
    lcd_flush();

    /* calibrate ACS712 zero-current offset (PWM and discharge are OFF) */
    _delay_ms(SIM_SETTLE_MS);
    uint32_t acc = 0;
    for (uint8_t i = 0; i < 8; i++) {
        acc += adc_sum16(ADC_CH_I);
#if CAL_GAP_MS
        _delay_ms(CAL_GAP_MS);
#endif
    }
    acc /= 8;
    if (acc > 6000 && acc < 10400) { i_zero_sum = (uint16_t)acc; cal_ok = 1; }
    else { lcd_set(1, "I SENSOR ERR"); lcd_flush(); _delay_ms(SENSOR_ERR_MS); }

    meas_t m = {0};
    measure(&m);
    uint32_t t0 = millis();                  /* sync periodic timers after boot delays */
    uint32_t t10 = t0, t20 = t0, t100 = t0, t_lcd = t0, t_probe = t0;
    state_t btn_from[3] = { ST_IDLE, ST_IDLE, ST_IDLE };   /* state when each key went down */
    state_t last_state = state;
    beep(lcd_ok ? 2 : 6);                    /* 6 quick beeps = no I2C LCD found */
    lcd_force = 1;

#if USE_WDT
    wdt_enable(WDTO_1S);                     /* from here a hang resets the MCU -> MOSFET OFF */
#endif

    for (;;) {
#if USE_WDT
        wdt_reset();
#endif
        uint32_t now = millis();

        if (now - t10 >= 10) {
            t10 += 10;
            state_t st0 = state;
            uint8_t ev = button_events();
            for (uint8_t b = 0; b < 3; b++) if (ev & (1 << b)) btn_from[b] = st0;

            if (ev & 4) {                                   /* BTN3: stop / clear (always) */
                stop_all(); state = ST_IDLE; alarm_on = 0; BUZZ_OFF();
                chg_acc = 0; beep(1); lcd_force = 1;        /* also leaves SET (saved below) */
            }
            if (ev & 1) {                                   /* BTN1: charge toggle / + */
                if (state == ST_SET)
                    set_adjust(+1, now);
                else if (IS_CHG(state)) {
#if !LIVE_ADJUST
                    stop_all(); state = ST_IDLE; beep(1);
#endif                                                      /* LIVE_ADJUST: on release */
                }
                else if (state == ST_IDLE || state == ST_FULL || state == ST_DONE)
                    start_charge(&m, now);
                lcd_force = 1;
            }
            if (ev & 2) {                                   /* BTN2: discharge toggle / - */
                if (state == ST_SET)
                    set_adjust(-1, now);
                else if (state == ST_DISCH) {
#if !LIVE_ADJUST
                    stop_all(); state = ST_IDLE; beep(1);
#endif                                                      /* LIVE_ADJUST: on release */
                }
                else if (state == ST_IDLE || state == ST_FULL || state == ST_DONE)
                    start_discharge(&m, now);
                lcd_force = 1;
            }

            /* BTN3 held >= 1 s, pressed in IDLE/FULL/DONE -> SET mode */
            if ((btn_down & 4) && btn_hold[2] == SET_HOLD_MS / 10 && state == ST_IDLE &&
                (btn_from[2] == ST_IDLE || btn_from[2] == ST_FULL || btn_from[2] == ST_DONE)) {
                stop_all(); state = ST_SET; set_t = now; beep(2); lcd_force = 1;
            }

            if (state == ST_SET) {                          /* SET mode auto-repeat */
                if ((btn_down & 1) && btn_from[0] == ST_SET && rpt_due(btn_hold[0], SET_RPT_MS / 10))
                    set_adjust(+1, now);
                if ((btn_down & 2) && btn_from[1] == ST_SET && rpt_due(btn_hold[1], SET_RPT_MS / 10))
                    set_adjust(-1, now);
            }
#if LIVE_ADJUST
            else if (IS_CHG(state)) {                       /* live adjust while charging */
                if ((btn_down & 1) && IS_CHG(btn_from[0]) && rpt_due(btn_hold[0], LIVE_HOLD_MS / 10))
                    iset_step(+1);
                if ((btn_down & 2) && IS_CHG(btn_from[1]) && rpt_due(btn_hold[1], LIVE_HOLD_MS / 10))
                    iset_step(-1);
                if ((btn_rel & 1) && IS_CHG(btn_from[0]) && btn_hold[0] < LIVE_HOLD_MS / 10)
                    { stop_all(); state = ST_IDLE; beep(1); lcd_force = 1; }   /* short BTN1 */
            }
            else if (state == ST_DISCH) {                   /* live adjust while discharging */
                if ((btn_down & 1) && btn_from[0] == ST_DISCH && rpt_due(btn_hold[0], LIVE_HOLD_MS / 10))
                    iset_step(+1);
                if ((btn_down & 2) && btn_from[1] == ST_DISCH && rpt_due(btn_hold[1], LIVE_HOLD_MS / 10))
                    iset_step(-1);
                if ((btn_rel & 2) && btn_from[1] == ST_DISCH && btn_hold[1] < LIVE_HOLD_MS / 10)
                    { stop_all(); state = ST_IDLE; beep(1); lcd_force = 1; }   /* short BTN2 */
            }
#endif
        }

        if (state == ST_SET && now - set_t >= SET_TIMEOUT_MS) {   /* auto save & exit */
            state = ST_IDLE; beep(1); lcd_force = 1;
        }

        if (now - t20 >= 20) {                              /* control loop 50 Hz */
            t20 += 20;
            measure(&m);
            if (IS_CHG(state))          charge_step(&m, now);
            else if (state == ST_DISCH) discharge_step(&m, now);
        }

        if (now - t100 >= 100) {                            /* coulomb counter */
            t100 += 100;
            if (IS_CHG(state) || state == ST_DISCH)
                chg_acc += (uint32_t)abs(m.i_mA);
        }

        /* persist the setpoint when leaving SET mode or when a charge/discharge
           session ends (covers live adjust); written only if the value changed   */
        if (state != last_state) {
            if (last_state == ST_SET || (IS_CHG(last_state) && !IS_CHG(state)) ||
                (last_state == ST_DISCH && state != ST_DISCH))
                iset_save_request();
            last_state = state;
        }
        ee_service();                                       /* never waits for the EEPROM */

        if (!lcd_ok && now - t_probe >= 1000) {             /* LCD missing / bus error: retry */
            t_probe = now;
            lcd_init();
            lcd_force = 1;
        }

        if (lcd_force || now - t_lcd >= LCD_REFRESH_MS) {   /* rebuild text, never blocks */
            t_lcd = now;
            lcd_force = 0;
            lcd_update(&m);
        }
        lcd_service();                                      /* at most 1 character per pass */

        leds_update(now);
        beep_service(now);
    }
}