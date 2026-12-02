/*
 * ==========================================================
 *  RADAR PIC16F877A - SERVO QUET 0-180 + HC-SR04 + LCD I2C
 *  Compiler: MPLAB XC8
 * ----------------------------------------------------------
 *  HC-SR04 : TRIG = RB0 (pin33)   ECHO = RB1 (pin34)
 *  SERVO   : RC1 (pin16)
 *  LCD I2C : SCL = RC3 (pin18)    SDA = RC4 (pin23)
 *
 *  LCD:
 *    Dong 1: Goc:090 VC:KHONG   (VC = KHONG / CO / GAN!!)
 *    Dong 2: KC:123 cm
 *  Phat hien vat can -> servo DUNG lai, chu VC nhap nhay
 * ==========================================================
 */

#include <xc.h>
#include <stdint.h>

// ======================= CONFIG BITS =======================
#pragma config FOSC  = HS
#pragma config WDTE  = OFF
#pragma config PWRTE = ON
#pragma config BOREN = OFF
#pragma config LVP   = OFF
#pragma config CPD   = OFF
#pragma config WRT   = OFF
#pragma config CP    = OFF

// !!! SUA DUNG THEO THACH ANH THUC TE (4000000 / 8000000 / 20000000) !!!
#define _XTAL_FREQ 20000000UL

// ======================= KHAI BAO CHAN =====================
#define TRIG        RB0
#define ECHO        RB1
#define SCL_TRIS    TRISC3
#define SDA_TRIS    TRISC4
#define SDA_PIN     RC4

// ======================= THAM SO LCD =======================
#define LCD_BL      0x08
#define LCD_EN      0x04
#define LCD_RS      0x01

// ======================= THAM SO SERVO =====================
#define PULSE_START_MIN   1000   // us (1 ms)
#define PULSE_START_MAX   2000   // us (2 ms)
#define PULSE_LIMIT_MIN    600   // us (gioi han an toan)
#define PULSE_LIMIT_MAX   2400   // us
#define PULSE_EXPAND_STEP   50   // us moi dau sau moi luot quet

#define ANGLE_STEP          2    // buoc goc (do), phai chia het 180
#define SETTLE_FRAMES       2    // so khung xung cho servo on dinh

// ======================= THAM SO HC-SR04 ===================
#define ECHO_WAIT_US     5000UL
#define ECHO_MAX_US     12000UL
#define NO_OBJECT        999
#define DETECT_CM        100     // <= 100 cm : co vat can
#define WARN_CM           20     // <= 20 cm  : vat can rat gan

// ======================= THAM SO DUNG LAI ==================
#define HOLD_FRAMES      130     // thoi gian dung lai (~2.5 giay)
#define BLINK_FRAMES      25     // chu ky nhap nhay (~0.5 giay)
#define ONCE_PER_OBJECT    1     // 1: moi vat can dung 1 lan | 0: dung o moi goc co vat can

// ======================= BIEN TOAN CUC =====================
static uint8_t  portc_sh  = 0;
static uint8_t  lcd_addr  = 0x4E;
static uint8_t  lcd_found = 0;
static uint16_t pulse_min = PULSE_START_MIN;
static uint16_t pulse_max = PULSE_START_MAX;

// ==========================================================
//  TIMER1 : prescaler 1:2 -> 1 tick = 8/XTAL (us)
// ==========================================================
#define T1_TICKS(us)  ((uint16_t)(((uint32_t)(us) * (_XTAL_FREQ / 100000UL)) / 80UL))

static void t1_start(void)
{
    T1CON = 0x10;
    TMR1H = 0; TMR1L = 0;
    T1CON = 0x11;
}

static void t1_stop(void) { T1CON = 0x10; }

static uint16_t t1_read(void)
{
    uint8_t h, l;
    do { h = TMR1H; l = TMR1L; } while (h != TMR1H);
    return ((uint16_t)h << 8) | l;
}

// ==========================================================
//  I2C MEM (bit-bang)
// ==========================================================
static void i2c_delay(void) { __delay_us(5); }

static inline void scl_hi(void) { SCL_TRIS = 1; }
static inline void scl_lo(void) { SCL_TRIS = 0; }
static inline void sda_hi(void) { SDA_TRIS = 1; }
static inline void sda_lo(void) { SDA_TRIS = 0; }

static void i2c_start(void)
{
    sda_hi(); scl_hi(); i2c_delay();
    sda_lo(); i2c_delay();
    scl_lo(); i2c_delay();
}

static void i2c_stop(void)
{
    sda_lo(); i2c_delay();
    scl_hi(); i2c_delay();
    sda_hi(); i2c_delay();
}

static uint8_t i2c_write(uint8_t d)
{
    uint8_t ack;
    for (uint8_t i = 0; i < 8; i++) {
        if (d & 0x80) sda_hi(); else sda_lo();
        i2c_delay();
        scl_hi(); i2c_delay();
        scl_lo(); i2c_delay();
        d <<= 1;
    }
    sda_hi(); i2c_delay();
    scl_hi(); i2c_delay();
    ack = (SDA_PIN == 0) ? 1 : 0;
    scl_lo(); i2c_delay();
    return ack;
}

static uint8_t i2c_probe(uint8_t addr)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write(addr);
    i2c_stop();
    return ack;
}

// tu dong tim dia chi PCF8574 / PCF8574A
static void lcd_find_addr(void)
{
    uint8_t a;
    lcd_found = 0;

    if (i2c_probe(0x4E)) { lcd_addr = 0x4E; lcd_found = 1; return; }
    if (i2c_probe(0x7E)) { lcd_addr = 0x7E; lcd_found = 1; return; }

    for (a = 0x40; a <= 0x4E; a += 2)
        if (i2c_probe(a)) { lcd_addr = a; lcd_found = 1; return; }
    for (a = 0x70; a <= 0x7E; a += 2)
        if (i2c_probe(a)) { lcd_addr = a; lcd_found = 1; return; }
}

// ==========================================================
//  LCD 1602 qua PCF8574 (4-bit)
// ==========================================================
static void lcd_nibble(uint8_t nib, uint8_t rs)
{
    uint8_t d = (nib & 0xF0) | LCD_BL | rs;
    i2c_start();
    i2c_write(lcd_addr);
    i2c_write(d | LCD_EN);
    i2c_write(d & (uint8_t)~LCD_EN);
    i2c_stop();
    __delay_us(100);
}

static void lcd_send(uint8_t v, uint8_t rs)
{
    lcd_nibble(v & 0xF0, rs);
    lcd_nibble((uint8_t)(v << 4), rs);
}

static void lcd_cmd(uint8_t c)
{
    lcd_send(c, 0);
    if (c < 4) __delay_ms(5);
    else       __delay_us(200);
}

static void lcd_char(char c)               { lcd_send((uint8_t)c, LCD_RS); }
static void lcd_goto(uint8_t r, uint8_t c) { lcd_cmd((uint8_t)((r ? 0xC0 : 0x80) + c)); }
static void lcd_print(const char *s)       { while (*s) lcd_char(*s++); }

static void lcd_init(void)
{
    __delay_ms(200);

    i2c_start();
    i2c_write(lcd_addr);
    i2c_write(LCD_BL);
    i2c_stop();
    __delay_ms(50);

    lcd_nibble(0x30, 0); __delay_ms(10);
    lcd_nibble(0x30, 0); __delay_ms(2);
    lcd_nibble(0x30, 0); __delay_ms(2);
    lcd_nibble(0x20, 0); __delay_ms(2);

    lcd_cmd(0x28);
    lcd_cmd(0x08);
    lcd_cmd(0x01);
    lcd_cmd(0x06);
    lcd_cmd(0x0C);
}

static void lcd_num(uint16_t n, uint8_t width, char pad)
{
    char buf[5];
    uint8_t i = 0;
    do { buf[i++] = (char)('0' + (n % 10)); n /= 10; } while (n && i < 5);
    while (width > i) { lcd_char(pad); width--; }
    while (i) lcd_char(buf[--i]);
}

// ==========================================================
//  SERVO (xung tao bang Timer1)
//  Bat dau 1ms-2ms, sau moi luot quet mo rong dan
// ==========================================================
static uint16_t angle_to_us(uint8_t angle)
{
    return pulse_min + (uint16_t)(((uint32_t)angle * (pulse_max - pulse_min)) / 180UL);
}

static void servo_pulse(uint16_t us)
{
    uint16_t ticks = T1_TICKS(us);
    t1_start();
    portc_sh |= 0x02;  PORTC = portc_sh;
    while (t1_read() < ticks);
    portc_sh &= (uint8_t)~0x02; PORTC = portc_sh;
    t1_stop();
}

static void servo_frame(uint16_t us)
{
    servo_pulse(us);
    __delay_ms(17);
}

static void servo_hold(uint8_t angle, uint8_t frames)
{
    uint16_t us = angle_to_us(angle);
    while (frames--) servo_frame(us);
}

static void expand_range(void)
{
    if (pulse_min > PULSE_LIMIT_MIN + PULSE_EXPAND_STEP) pulse_min -= PULSE_EXPAND_STEP;
    else pulse_min = PULSE_LIMIT_MIN;

    if (pulse_max < PULSE_LIMIT_MAX - PULSE_EXPAND_STEP) pulse_max += PULSE_EXPAND_STEP;
    else pulse_max = PULSE_LIMIT_MAX;
}

// ==========================================================
//  HC-SR04
// ==========================================================
static uint16_t read_distance(void)
{
    uint16_t t;
    uint32_t us;
    uint16_t cm;

    TRIG = 1;
    __delay_us(12);
    TRIG = 0;

    t1_start();
    while (!ECHO) {
        if (t1_read() > T1_TICKS(ECHO_WAIT_US)) { t1_stop(); return NO_OBJECT; }
    }

    t1_start();
    while (ECHO) {
        if (t1_read() > T1_TICKS(ECHO_MAX_US)) { t1_stop(); return NO_OBJECT; }
    }
    t = t1_read();
    t1_stop();

    us = ((uint32_t)t * 80UL) / (_XTAL_FREQ / 100000UL);
    cm = (uint16_t)(us / 58UL);
    if (cm < 2) return NO_OBJECT;
    return cm;
}

// quay servo toi goc, doi on dinh, roi do (dong bo servo <-> HC-SR04)
static uint16_t scan_position(uint8_t angle)
{
    uint16_t us = angle_to_us(angle);
    uint8_t i;

    for (i = 0; i < SETTLE_FRAMES; i++) servo_frame(us);

    servo_pulse(us);
    __delay_ms(2);
    return read_distance();
}

// do lai de xac nhan vat can (tranh bao nham do nhieu)
static uint16_t confirm_distance(uint8_t angle)
{
    uint16_t us = angle_to_us(angle);

    servo_frame(us);
    servo_pulse(us);
    __delay_ms(2);
    return read_distance();
}

// ==========================================================
//  HIEN THI LCD
//    Dong 1: Goc:090 VC:KHONG
//    Dong 2: KC:123 cm
// ==========================================================
static void lcd_layout(void)
{
    lcd_goto(0, 0); lcd_print("Goc:000 VC:KHONG");
    lcd_goto(1, 0); lcd_print("KC:--- cm       ");
}

// trang thai vat can (o cot 11, dai 5 ky tu)
static void show_status(uint16_t dist)
{
    lcd_goto(0, 11);
    if (dist >= NO_OBJECT || dist > DETECT_CM) lcd_print("KHONG");
    else if (dist <= WARN_CM)                  lcd_print("GAN!!");
    else                                       lcd_print("CO   ");
}

static void show_data(uint8_t angle, uint16_t dist)
{
    lcd_goto(0, 4);
    lcd_num(angle, 3, '0');

    show_status(dist);

    lcd_goto(1, 3);
    if (dist >= NO_OBJECT) lcd_print("---");
    else                   lcd_num(dist, 3, ' ');
}

// DUNG lai o goc co vat can, chu trang thai nhap nhay
static void hold_on_obstacle(uint8_t angle, uint16_t dist)
{
    uint16_t us = angle_to_us(angle);
    uint16_t i;
    uint8_t  on = 0;

    for (i = 1; i <= HOLD_FRAMES; i++)
    {
        servo_frame(us);                     // van cap xung de servo giu goc

        if ((i % BLINK_FRAMES) == 0)
        {
            on = !on;
            if (on) { lcd_goto(0, 11); lcd_print("     "); }
            else    show_status(dist);
        }
    }
    show_status(dist);
}

// ==========================================================
//  MAIN
// ==========================================================
void main(void)
{
    ADCON1 = 0x06;              // tat ADC, cac chan A/E la digital

    TRISB0 = 0;                 // TRIG output
    TRISB1 = 1;                 // ECHO input
    TRIG   = 0;

    TRISC1 = 0;                 // SERVO output
    portc_sh = 0;
    PORTC = 0;

    SCL_TRIS = 1;               // I2C: tha noi, tro keo len
    SDA_TRIS = 1;

    t1_stop();
    __delay_ms(300);

    lcd_find_addr();
    lcd_init();

    lcd_goto(0, 0); lcd_print("RADAR PIC16F877A");
    lcd_goto(1, 0); lcd_print(lcd_found ? "San sang...     " : "LCD khong ACK!  ");

    servo_hold(0, 60);          // dua servo ve goc 0
    lcd_cmd(0x01);
    lcd_layout();

    int16_t  angle    = 0;
    int8_t   dir      = ANGLE_STEP;
    uint8_t  prev_hit = 0;

    while (1)
    {
        uint16_t d   = scan_position((uint8_t)angle);
        uint8_t  hit = 0;

        // co vat can -> do lai de xac nhan
        if (d <= DETECT_CM)
        {
            d = confirm_distance((uint8_t)angle);
            if (d <= DETECT_CM) hit = 1;
        }

        show_data((uint8_t)angle, d);

        // xac nhan co vat can -> servo DUNG lai de nhin kip
#if ONCE_PER_OBJECT
        if (hit && !prev_hit)
#else
        if (hit)
#endif
        {
            hold_on_obstacle((uint8_t)angle, d);
        }
        prev_hit = hit;

        // het mot luot quet -> doi chieu va mo rong xung
        if ((dir > 0 && angle >= 180) || (dir < 0 && angle <= 0))
        {
            expand_range();
            dir = -dir;
            prev_hit = 0;
        }

        angle += dir;
    }
}