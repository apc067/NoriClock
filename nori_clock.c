//
// nori_clock.c
//
// Nori Clock - Clock with the Noritake GU140X32F-7003 vacuum fluorescent display
// (Revival of the PCMF hardware)
//
// Written by Peter Csaszar (Nixiana.com)
//
//=======================
// Hardware configuration
//=======================
//
// CPU clock:
//  - Source: External Oscillator: 16 MHz TCXO -> Fosc = 16 MHz
//
// Peripheral modules:
//
//  - Timer 0:
//     - Use: System tick timer
//     - Clock source: Internal
//     - Clock: 4 MHz @ Fosc = 16 MHz (prescaler: none)
//     - Interrupt-on-Overflow: Yes
//     - Interrupt priority: Single (only)
//     - Mode: 16-bit
//
//  - Timer 1:
//     - Use: Delay time base
//     - Clock source: Internal
//     - Clock: 1 MHz @ Fosc = 16 MHz (prescaler: 1:4)
//     - Interrupt-on-Overflow: No
//     - Mode: 16-bit
//     - T1 Oscillator: Disabled
//     - Synchronization: No
//    Notes:
//     - The prescaler is adjusted such that the timer frequency is 1 MHz or lower. This allows
//       using the timer for de-facto microsecond-resolution delays up to 65 ms; for oscillator
//       frequencies not an even multiple of 4 MHz, delay_us() will err on the side of caution
//       (i.e., longer-than-specified delays).
//     - The delay will not be accurate for very short periods (below ~10 us) due to overhead,
//       esp. at lower Fosc values.
//
//  - Master Synchronous Serial Port (MSSP):
//     - Use: Serial interface to VFD
//     - Feature: SPI
//     - Clock: 1 MHz @ Fosc = 16 MHz (prescaler: 1/16, selected according to F_VFD_SPI_MAX)
//     - Mode: Master
//     - Bus Mode: 11 (CKP/CPOL=1 [High idle clock polarity]; CKE/CPHA=1 [Output on idle->active])
//     - Input Sample Phase: Don't-care (set to SMP=0 [middle of data output period])
//
// Port bits:
//
//  - RA6 (OSC-O): CLKO (for frequency measurement)
//  - RA7 (OSC-I): CLKI <- TCXO output
//
//  - RB1 (I): User Button (sampled)
//
//  - RC2 (O): Debug signal for testpoint (repurposed from legacy PCMF ring signal input)
//  - RC3 (O/SPI-O): SPI SCK [Serial Clock] -> VFD SCK input
//  - RC4 (I/SPI-I): SPI SDI [Serial Data In] (not used - see note below)
//  - RC5 (O/SPI-O): SPI SDO [Serial Data Out] -> VFD SIN input
//  - RC6 (I): VFD Busy <- VFD SBUSY output
//  - RC7 (O): VFD Reset -> VFD RESET input
//
//  - RD2 (O): DST indicator LED
//
// Note: The VFD does not send data, therefore it doesn't even have a MISO line, but the PIC's SPI
//       module configures RC4 as input. To prevent floating, it is grounded on the PCB.
//
// Interrupts (single priority mode):
//
//  - Timer 0 overflow

// Chip Configuration (overriding defaults)

#pragma config OSC = EC         // External oscillator; RA6&7 not available (Default: RC)
#pragma config PWRT = ON        // Power-on Timer enabled (Default: OFF)
#pragma config WDTPS = 2048     // WD Timer postscaler -> 8 s (Default: 32768)
#pragma config PBADEN = OFF     // PORTB A/D channels disabled (Default: ON)
#pragma config LVP = OFF        // Single-supply ICSP disabled (Default: ON)

// Include files

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <p18f4520.h>
#include <pconfig.h>
#include <delays.h>
#include <spi.h>
#include <timers.h>

// Firmware version

#define FW_VERSION          "2.4.0"

// Customization

#define LONG_PRESS_MS       750                             // Long button press min duration [ms]
#define SPLASH_SCREEN_S     3                               // Splash screen duration [s]

// Fixed system parameters

#define F_OSC               16000000UL                      // MCU oscillator frequency
#define CLK_PER_INSTR       4                               // MCU clock cycles per instruction
#define F_ICYCLE            (F_OSC / CLK_PER_INSTR)         // MCU instruction cycle frequency
#define F_TICK              100                             // Timer 0 interrupt frequency (period: 10 ms)
#define F_VFD_SPI_MAX       1500000UL                       // VFD SPI max clock frequency (well within spec)
#define VFD_RESET_PULSE_US  2000                            // VFD reset pulse duration [us]
#define VFD_RESET_RECOV_US  5                               // VFD post-reset recovery time [us]
#define TIMER0_PRESC_DIV    1                               // Timer 0 prescaler divider
#define TIMER0_PRESC_CFG    T0_PS_1_1                       // Timer 0 prescaler config constant
#define TIMER0_COUNT_CORR   1                               // Timer 0 count correction - calc'd from DOE
#define TIMER0_RELOAD_LTCY  10                              // Instruction cycles between Timer 0 overflow & reload
#define LEAP_SEC_THROTTLE   1832                            // Leap second throttle (1: every second) - calc'd from DOE
#define SEC_TICK_MODIFIER   1                               // +/-1: Leap second is longer/shorter; 0: Unused

// Adjusted system parameters

#if F_ICYCLE > F_VFD_SPI_MAX                                // SPI clock prescaler
#define SPI_PRESC_CFG       SPI_FOSC_16
#else
#define SPI_PRESC_CFG       SPI_FOSC_4
#endif

#if F_ICYCLE > 4000000UL                                    // Timer 1 prescaler
#define TIMER1_PRESC_DIV    8
#define TIMER1_PRESC_CFG    T1_PS_1_8
#elif F_ICYCLE > 2000000UL
#define TIMER1_PRESC_DIV    4
#define TIMER1_PRESC_CFG    T1_PS_1_4
#elif F_ICYCLE > 1000000UL
#define TIMER1_PRESC_DIV    2
#define TIMER1_PRESC_CFG    T1_PS_1_2
#else
#define TIMER1_PRESC_DIV    1
#define TIMER1_PRESC_CFG    T1_PS_1_1
#endif

// GPIOs

#define PIN_BUTTON          PORTBbits.RB1                   // User button input (active low)
#define PIN_DEBUG           PORTCbits.RC2                   // Debug signal for testpoint
#define PIN_VFDSCK          PORTCbits.RC3                   // VFD SPI SCLK output (initially GPIO)
#define PIN_VFDSIN          PORTCbits.RC5                   // VFD SPI MOSI output (initially GPIO)
#define PIN_VFDBUSY         PORTCbits.RC6                   // VFD busy signal input
#define PIN_VFDRESET        PORTCbits.RC7                   // VFD reset output (active low)
#define PIN_LED             PORTDbits.RD2                   // DST indicator LED output

// Timer-related calculations

#define F_TIMER0            (F_ICYCLE / TIMER0_PRESC_DIV)           // Timer 0 [prescaled] clock frequency
#define TIMER0_COUNT        (F_TIMER0 / F_TICK)                     // Timer 0 theoretical counter divider
#define TIMER0_COUNT_ADJ    (TIMER0_COUNT + TIMER0_COUNT_CORR)      // Timer 0 adjusted counter divider
#define TIMER0_COUNT_REQD   (TIMER0_COUNT_ADJ - TIMER0_RELOAD_LTCY) // Timer 0 required count (discount reload latency)
#define TIMER0_RELOAD       (0x10000 - TIMER0_COUNT_REQD)           // Timer 0 reload value
#define TIMER0_RELOAD_HI    (TIMER0_RELOAD / 256)                   // Timer 0 reload high byte
#define TIMER0_RELOAD_LO    (TIMER0_RELOAD % 256)                   // Timer 0 reload low byte
#define LONG_PRESS_TICK     (LONG_PRESS_MS / (1000 / F_TICK))       // Min long button press ticks

// Clock-related definitions

enum {                                                      // Clock & config dials
    FULL_CLOCK = -1,
    CLOCK_SECONDS = 0,
    CLOCK_MINUTES,
    CLOCK_HOURS,
    CLOCK_DAY,
    CLOCK_MONTH,
    CLOCK_YEAR,
    CONFIG_HR_FORMAT,
    CONFIG_DATE_FORMAT,
    CONFIG_DST_OPTION,
    NUM_ALL_DIALS
};

#define NUM_CLOCK_DIALS     (CLOCK_YEAR + 1)
#define NUM_MONTHS          12
#define MONTH_FEBRUARY      1
#define YEAR_CENTURY        20

// Field-related definitions

#define FIELD_NONE          -1
#define NUM_CLOCK_FIELDS    NUM_CLOCK_DIALS
#define NUM_ALL_FIELDS      NUM_ALL_DIALS

#define IN_SETTING(f)       ((f) != FIELD_NONE)             // Check if in setting mode

// Configuration-related definitions

enum {                                                      // Hour formats
    HR_FORMAT_24 = 0,
    HR_FORMAT_12,
    NUM_HR_FORMATS
};

enum {                                                      // Date formats
    DATE_FORMAT_MDY = 0,
    DATE_FORMAT_YMD,
    DATE_FORMAT_DMY,
    NUM_DATE_FORMATS
};

enum {                                                      // DST options
    DST_DISABLED = 0,
    DST_ENABLED,
    NUM_DST_OPTIONS
};

// Display-related definitions

enum {                                                      // Display modes
    DISP_NORMAL_BRIGHT = 0,
    DISP_NORMAL_DIMMED,
    DISP_INVERTED_BRIGHT,       // For pixel health recovery
    DISP_INVERTED_DIMMED,
    DISP_FULL_ON,               // For pixel health testing
    DISP_FULL_OFF,              // For complete darkness; filaments powered off
    NUM_DISP_MODES
};

// ISR-related definitions

enum {                                                      // ISR events
    ISR_NONE = 0,
    ISR_SECOND_PASSED,
    ISR_REGULAR_PRESS,
    ISR_SETTING_PRESS,
    ISR_ENTER_SETTING,
    ISR_CLOCK_SETTING,
    ISR_CONFIG_SETTING,
    ISR_EXIT_SETTING,
    ISR_SECONDS_FROZEN,
    ISR_SECONDS_UNFROZEN
};

enum {                                                      // Button actions
    BA_NONE = 0,
    BA_SHORT_PRESS,
    BA_LONG_PRESS
};

// VFD control sequences

#define VFD_CLS             "\x0c"                          // Clear screen
#define VFD_HOME            "\x0b"                          // Home cursor, without clear screen
#define VFD_VERT_MAG_ON     "\x1f(g@\x01\x02"               // Vertically magnified font on
#define VFD_FULL_MAG_ON     "\x1f(g@\x02\x02"               // Fully magnified font on
#define VFD_MAG_OFF         "\x1f(g@\x01\x01"               // Magnified font off
#define VFD_REV_ON          "\x1fr\x01"                     // Inverted font on
#define VFD_REV_OFF         "\x1fr\xff"                     // Inverted font off
#define VFD_SHORT_BLINK     "\x1f(a\x11\x02\x02\x02\x01"    // One short flash
#define VFD_LONG_BLINK      "\x1f(a\x11\x02\x02\x02\x03"    // Three short flashes
#define VFD_FLASH_SCR_ON    "\x1f(a\x11\x01\x23\x23\xff"    // Turn on screen-flashing
#define VFD_FLASH_SCR_OFF   "\x1f(a\x11\xff\x1\x1\xff"      // Turn off screen-flashing
#define VFD_POWER_ON        "\x1f(a@\x01"                   // Power on (filaments on)
#define VFD_POWER_OFF       "\x1f(a@\xff"                   // Power off (filaments off)
#define VFD_ALL_PIXELS      "\x1f(a@\x03"                   // All pixels lit
#define VFD_BRIGHT          "\x1fX\x08"                     // Maximum brightness
#define VFD_DIM             "\x1fX\x02"                     // Dimmed brightness

// VFD geometry

#define VFD_ROWS            4                               // Number of VFD rows
#define VFD_COLS            20                              // Number of VFD columns

// Other definitions

#define MSG_BUFF_SIZE       64                              // VFD message buffer size
#define DISPLAY_STR_SIZE    20                              // Display field string size for each clock dial

// Typedefs

typedef unsigned char       byte;
typedef char                sbyte;
typedef unsigned int        word;

// Main code global variables

char msg_buff[MSG_BUFF_SIZE];                               // VFD message buffer
char display_strings[NUM_CLOCK_DIALS][DISPLAY_STR_SIZE];    // Display field strings for each clock dial
byte display_mode = DISP_NORMAL_BRIGHT;                     // Current display mode

// ISR global variables

volatile byte dst_status = 0;                               // Daylight Saving Time status (0: standard time, 1: DST)

// Global variables modified in ISR & read in main code

volatile byte isr_event = ISR_NONE;                         // ISR event indicator
volatile byte sec_freeze = 1;                               // Seconds are frozen if adjusted or upon boot
volatile sbyte selected_field = 0;                          // Display field under setting (-1: not in setting mode)
volatile byte clock[NUM_ALL_DIALS] = {
    0, 0, 0, 0, 0, 26,                                      // THE CLOCK: Seconds, minutes, hours, day, month, year
    HR_FORMAT_24, DATE_FORMAT_MDY, DST_ENABLED              // Config: Hour format, date format, DST option
};
volatile byte clock_dow;                                    // Day-of-week for current date (0: Sun, 1: Mon, ... 6: Sat)

// Clock-related lookup tables (mostly read-only)

byte clock_limits[NUM_ALL_DIALS] = {                        // Limit for each dial
    60, 60, 24, 0, 12, 100,                                 // Actual clock dials (with caveat for month)
    NUM_HR_FORMATS, NUM_DATE_FORMATS, NUM_DST_OPTIONS       // Config dials
};

const rom byte field_to_dial_lut[NUM_DATE_FORMATS][NUM_ALL_DIALS] = {       // Display field to clock dial lookup
    { 2, 1, 0, 4, 3, 5,                                                     //   MM-DD-YYYY
      CONFIG_HR_FORMAT, CONFIG_DATE_FORMAT, CONFIG_DST_OPTION },
    { 2, 1, 0, 5, 4, 3,                                                     //   YYYY-MM-DD
      CONFIG_HR_FORMAT, CONFIG_DATE_FORMAT, CONFIG_DST_OPTION },
    { 2, 1, 0, 3, 4, 5,                                                     //   DD-MM-YYYY
      CONFIG_HR_FORMAT, CONFIG_DATE_FORMAT, CONFIG_DST_OPTION }
};

const rom byte clock_digits[NUM_CLOCK_DIALS] = {            // Number of digits to display for each clock dial
    2, 2, 2, 2, 2, 4
};

const rom word clock_offsets[NUM_CLOCK_DIALS] = {           // Offset to add to each clock dial for display
    0, 0, 0, 1, 1, (word)YEAR_CENTURY * 100
};

byte month_lengths[NUM_MONTHS] = {                          // Days in each month (with caveat for February)
    31, 0, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31
};

const rom byte month_offsets[][NUM_MONTHS] = {              // Month offsets for day-of-week calculation
    { 0, 3, 3, 6, 1, 4, 6, 2, 5, 0, 3, 5 },                 //   Regular year
    { 0, 3, 4, 0, 2, 5, 0, 3, 6, 1, 4, 6 }                  //   Leap year
};

const rom char *dow_strings[] = {                           // Day-of-week strings
    "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"
};

// Daylight Saving definitions

const rom struct {                                          // DST change rules
    byte month;                                             //   Month (0-11)
    byte dow;                                               //   Day-of-week (0: Sun, 1: Mon, ... 6: Sat)
    byte dow_count;                                         //   Occurrence of day-of-week within the month
    byte hour;                                              //   Hour
} dst_rules[2] = {                                          // [0]: start, [1]: end
    { 2, 0, 2, 2 },
    { 10, 0, 1, 2 }
};

// Configuration strings

const rom char *hour_formats[NUM_HR_FORMATS] = {            // Hour format strings
    "24-hour", "12-hour"
};

const rom char *date_formats[NUM_DATE_FORMATS] = {          // Date format strings
    "MM-DD-YYYY", "YYYY-MM-DD", "DD-MM-YYYY"
};

const rom char *dst_options[NUM_DST_OPTIONS] = {            // DST option strings
    "Disabled", "Enabled "
};

byte calc_dow_and_dst(void);


//==============================
// Main Code
//==============================

// Blocking max 65.5 ms delay for peripheral interactions (see header note for limitations)

void delay_us(word us)
{
    WriteTimer1(0);
    while (ReadTimer1() <= us)
        ;
}


// Initialize MCU

void init_pic(void)
{
    // GPIO setup (unused pins set as outputs with 0 value)
    PORTA = 0x00;
    PORTB = 0x00;
    PORTC = 0x00;
    PORTD = 0x00;
    PORTE = 0x00;
    INTCON2bits.RBPU = 0;   // Port B pullups on
    TRISA = 0b00000000;
    TRISB = 0b00000010;     // Inputs: RB1 (User Button)
    TRISC = 0b01010000;     // Inputs: RC4 (SPI SDI), RC6 (VFD Busy)
    TRISD = 0b00000010;     // Inputs: RD1 (mfg. mistake: short to VFD Busy on PCB)
    TRISE = 0b00000000;

    // Interrupt setup
    RCONbits.IPEN = 0;      // Single priority mode
    INTCONbits.GIE = 1;     // Enable global interrupts
    INTCONbits.TMR0IE = 1;  // Enable Timer 0 interrupt

    // Peripheral setup (except SPI; done later)
    OpenTimer0(TIMER_INT_ON & T0_16BIT & T0_SOURCE_INT & TIMER0_PRESC_CFG);
    OpenTimer1(TIMER_INT_OFF & T1_16BIT_RW & T1_SOURCE_INT & TIMER1_PRESC_CFG &
               T1_OSC1EN_OFF & T1_SYNC_EXT_OFF);
}


// Initialize VFD
//
// Note: Right after reset, the VFD's synchronous serial interface has already got two
// bits of random value in its hopper; the exact cause of this is unknown. Because of
// this, exactly 6 "dummy" bits need to be dialed into the interface in order to get it
// back in sync, before the PIC's SPI module can be activated. If all the dummy bits are
// zero, the resulting character will be disregarded by the VFD, so no Clear Screen
// action is necessary. (Noritake Tech Support remains baffled by this phenomenon.)

void init_vfd(void)
{
    byte i;

    // Reset VFD
    PIN_VFDSIN = 0;
    PIN_VFDSCK = 1;
    delay_us(2000);
    PIN_VFDRESET = 1;

    // Recover from reset
    while (PIN_VFDBUSY)
        ;
    delay_us(5);

    // Clock in 6 "dummy" bits of 0
    for (i = 0; i < 6; i++) {
        Delay1TCY();
        PIN_VFDSCK = 0;
        Delay1TCY();
        PIN_VFDSCK = 1;
    }

    // Now ready to bring up the SPI module
    OpenSPI(SPI_PRESC_CFG, MODE_11, SMPMID);

}


// Write a character to VFD
//
// unsigned char c: Character to be written (can also be 0)

void putc_vfd(unsigned char c)
{
    byte s, d;
    unsigned char rev_c = 0;

    // Reverse the order of bits (PIC-VFD SPI incompatibility)
    for (s = 0x80, d = 0x01; s; s >>= 1, d <<= 1) {
        if (c & s) {
            rev_c |= d;
        }
    }

    // Wait while the VFD is busy
    while (PIN_VFDBUSY)
        ;

    // Send character to the VDF
    WriteSPI(rev_c);
}


// Write a string to VFD
//
// char *p: String to be written (null-terminated; actual zeros represented by 0xff)

void puts_vfd(char *p)
{
    unsigned char c;

    while ((c = *p++)) {
        putc_vfd(c == 0xff ? '\0' : c);
    }
}


// Show the splash screen

void splash_screen(void)
{
    byte ctdn = SPLASH_SCREEN_S;

    puts_vfd(strcpypgm2ram(msg_buff, VFD_CLS VFD_FULL_MAG_ON "Nori Clock" VFD_MAG_OFF));
    puts_vfd(strcpypgm2ram(msg_buff, "   by Nixiana.com   "));
    puts_vfd(strcpypgm2ram(msg_buff, "  FW Version " FW_VERSION));
    while (ctdn--) {
        isr_event = ISR_NONE;
        while (!isr_event)
            ;
    }
    puts_vfd(strcpypgm2ram(msg_buff, VFD_CLS));
}


// Return the number of days in February, based on current year (lucky 2000!)

byte month_length_feb(void)
{
    return clock[CLOCK_YEAR] % 4 ? 28 : 29;
}


// Print the clock to the VFD

void print_clock(void)
{
    byte field, dial;
    byte col;
    byte hour;
    // Arguments for "%s" (must be in the data memory)
    char rev_str[4], unrev_str[4];
    char dow_str[4];
    char time_pre_str[16], time_post_str[32];

    // Handle the hour format
    if (clock[CONFIG_HR_FORMAT] == HR_FORMAT_24) {
        hour = clock[CLOCK_HOURS];
        strcpypgm2ram(time_pre_str, VFD_FULL_MAG_ON " ");
        strcpypgm2ram(time_post_str," " VFD_MAG_OFF);
    } else {
        hour = clock[CLOCK_HOURS] % 12;
        if (hour == 0) {
            hour = 12;
        }
        strcpypgm2ram(time_pre_str, VFD_VERT_MAG_ON " " VFD_FULL_MAG_ON);
        strcpypgm2ram(time_post_str, clock[CLOCK_HOURS] < 12 ? VFD_VERT_MAG_ON " " VFD_MAG_OFF "A \n\b\bM "
                                                             : VFD_VERT_MAG_ON " " VFD_MAG_OFF "P \n\b\bM ");
    }

    // Calculate string for each display field
    for (field = 0; field < NUM_CLOCK_DIALS; field++) {
        dial = field_to_dial_lut[clock[CONFIG_DATE_FORMAT]][field];
        strcpypgm2ram(rev_str, field == selected_field ? VFD_REV_ON : "");
        strcpypgm2ram(unrev_str, field == selected_field ? VFD_REV_OFF : "");
        sprintf(display_strings[field],
                dial == CLOCK_HOURS && clock[CONFIG_HR_FORMAT] == HR_FORMAT_12 ? "%s%*u%s" : "%s%0*u%s",
                rev_str,
                clock_digits[dial],
                dial == CLOCK_HOURS ? hour : clock[dial] + clock_offsets[dial],
                unrev_str);
    }

    // Print time
    sprintf(msg_buff, VFD_HOME "%s%s:%s:%s%s",
            time_pre_str, display_strings[0], display_strings[1], display_strings[2], time_post_str);
    puts_vfd(msg_buff);

    // Print separator row
    for (col = 0; col < VFD_COLS; col++) {
        putc_vfd(col == clock[CLOCK_SECONDS] / (60 / VFD_COLS) ? '|' : '-');
    }

    // Print date
    strcpypgm2ram(dow_str, dow_strings[clock_dow]);
    sprintf(msg_buff, "  %s-%s-%s (%s)  ",
            display_strings[3], display_strings[4], display_strings[5], dow_str);
    puts_vfd(msg_buff);
}


// Update the display

void update_display(void)
{
    char cfg_str[12];

    if (selected_field < NUM_CLOCK_FIELDS) {
        if (IN_SETTING(selected_field) || display_mode < DISP_FULL_ON) {
            print_clock();
        }
    } else if (selected_field == CONFIG_HR_FORMAT) {
        strcpypgm2ram(cfg_str, hour_formats[clock[CONFIG_HR_FORMAT]]);
        sprintf(msg_buff, VFD_HOME "Hour Format:\r\n\n" VFD_FULL_MAG_ON "%s" VFD_MAG_OFF, cfg_str);
        puts_vfd(msg_buff);
    } else if (selected_field == CONFIG_DATE_FORMAT) {
        strcpypgm2ram(cfg_str, date_formats[clock[CONFIG_DATE_FORMAT]]);
        sprintf(msg_buff, VFD_HOME "Date Format:\r\n\n" VFD_FULL_MAG_ON "%s" VFD_MAG_OFF, cfg_str);
        puts_vfd(msg_buff);
    } else if (selected_field == CONFIG_DST_OPTION) {
        strcpypgm2ram(cfg_str, dst_options[clock[CONFIG_DST_OPTION]]);
        sprintf(msg_buff, VFD_HOME "Daylight Saving:\r\n\n" VFD_FULL_MAG_ON "%s" VFD_MAG_OFF, cfg_str);
        puts_vfd(msg_buff);
    }
}


// Main

void main(void)
{
    byte vfd_dim = 0;
    byte reconfig_display = 0;

    // Startup
    init_pic();
    init_vfd();
    splash_screen();
    calc_dow_and_dst();

    // Main loop
    while (1) {
        // Wait for an event
        PIN_DEBUG = 1;                              // Indicate idle state with a high level
        while (!isr_event)
            ;
        PIN_DEBUG = 0;

        // Pet the poodle
        ClrWdt();

        // Give visual feedback for the event
        switch (isr_event) {
        case ISR_ENTER_SETTING:
            strcpypgm2ram(msg_buff, VFD_POWER_ON VFD_BRIGHT VFD_REV_OFF VFD_SHORT_BLINK);
            break;
        case ISR_CONFIG_SETTING:
            strcpypgm2ram(msg_buff, VFD_CLS);
            break;
        case ISR_EXIT_SETTING:
            strcpypgm2ram(msg_buff, VFD_CLS VFD_LONG_BLINK);
            reconfig_display = 1;
            break;
        case ISR_SECONDS_FROZEN:
            strcpypgm2ram(msg_buff, VFD_CLS VFD_FLASH_SCR_ON);
            break;
        case ISR_SECONDS_UNFROZEN:
            strcpypgm2ram(msg_buff, VFD_FLASH_SCR_OFF);
            reconfig_display = 1;
            break;
        case ISR_REGULAR_PRESS:
            display_mode = (display_mode + 1) % NUM_DISP_MODES;
            reconfig_display = 1;
            // Fall-through intentional
        case ISR_SECOND_PASSED:
        case ISR_CLOCK_SETTING:
        case ISR_SETTING_PRESS:
            *msg_buff = '\0';
            break;
        }
        puts_vfd(msg_buff);
        isr_event = ISR_NONE;

        // Reconfigure the display per the selected mode
        if (reconfig_display) {
            puts_vfd(strcpypgm2ram(msg_buff, display_mode % 2 ? VFD_DIM : VFD_BRIGHT));
            puts_vfd(strcpypgm2ram(msg_buff, display_mode >= DISP_INVERTED_BRIGHT ? VFD_REV_ON : VFD_REV_OFF));
            puts_vfd(strcpypgm2ram(msg_buff, display_mode == DISP_FULL_OFF ? VFD_POWER_OFF : VFD_POWER_ON));
            puts_vfd(strcpypgm2ram(msg_buff, display_mode == DISP_FULL_ON ? VFD_ALL_PIXELS : ""));
            reconfig_display = 0;
        }

        // Update the display
        update_display();
    }
}


//==============================
// Interrupt Context
//==============================

// Calculate the current day-of-week & DST status
//
// Returns: DST status (0: standard time, 1: DST)
//
// Note: Also called after boot for the initial DOW

byte calc_dow_and_dst(void)
{
    byte cent_year;
    byte dow_jan1, dow_month1;
    byte dst_day;
    byte dst_case;

    // Calculate day of week (Gauss's algorithm)
    cent_year = (clock[CLOCK_YEAR] ? clock[CLOCK_YEAR] : 5) - 1;  // ?: -> Year 2000 fix, for sake of completeness
    dow_jan1 = (1 + 5 * (cent_year % 4) + 3 * (word)cent_year + 5 * (YEAR_CENTURY % 4)) % 7;
    dow_month1 = (dow_jan1 + month_offsets[!(clock[CLOCK_YEAR] % 4)][clock[CLOCK_MONTH]]) % 7;
    clock_dow = (dow_month1 + clock[CLOCK_DAY]) % 7;

    // DST not enabled -> quick reject
    if (clock[CONFIG_DST_OPTION] == DST_DISABLED) {
        return 0;
    }

    // Trivial months
    if (clock[CLOCK_MONTH] < dst_rules[0].month || clock[CLOCK_MONTH] > dst_rules[1].month) {
        return 0;
    } else if (clock[CLOCK_MONTH] > dst_rules[0].month && clock[CLOCK_MONTH] < dst_rules[1].month) {
        return 1;
    }

    // Trivial days within changeover months
    // Note: dst_case also represents the "before" DST status
    if (clock[CLOCK_MONTH] == dst_rules[0].month) {
        dst_case = 0;
    } else {
        dst_case = 1;
    }
    dst_day = (dst_rules[dst_case].dow - dow_month1) % 7 + (dst_rules[dst_case].dow_count - 1) * 7;
    if (clock[CLOCK_DAY] < dst_day) {
        return dst_case;
    } else if (clock[CLOCK_DAY] > dst_day) {
        return !dst_case;
    }

    // Changeover days
    if (clock[CLOCK_HOURS] < dst_rules[dst_case].hour) {
        return dst_case;
    } else {
        return !dst_case;
    }
}


// Advance the clock dials(s)
//
// sbyte adv_dial: Full clock advance (-1) vs. clock dial advanced in setting mode (>=0)

void advance_clock(sbyte adv_dial)
{
    byte dial, start_dial, end_dial;
    static byte prev_dst_status = 0;

    // Setup
    month_lengths[MONTH_FEBRUARY] = month_length_feb();
    clock_limits[CLOCK_DAY] = month_lengths[clock[CLOCK_MONTH]];

    if (adv_dial == FULL_CLOCK) {
        start_dial = CLOCK_SECONDS;
        end_dial = CLOCK_YEAR;
    } else {
        start_dial = adv_dial;
        end_dial = adv_dial;
    }

    // Turn the dial(s)
    for (dial = start_dial; dial <= end_dial; dial++) {
        clock[dial]++;
        if (clock[dial] >= clock_limits[dial]) {    // >=: In case day is beyond limit due to changed month/year
            clock[dial] = 0;
        } else {
            break;
        }
    }

    // Freeze seconds if adjusted in setting mode
    if (adv_dial == CLOCK_SECONDS) {
        sec_freeze = 1;
    }

    // Recalculate February day limit if year is adjusted in setting mode
    // Note: Month adjustment will not affect day value until exiting setting mode
    if (adv_dial == CLOCK_YEAR) {
        month_lengths[MONTH_FEBRUARY] = month_length_feb();
    }

    // Handle DST
    // Notes:
    //  - In setting mode NO adjustment is made, even if the clock is still ticking
    //    (DST status will be updated upon exiting setting mode)
    //  - It is assumed that the DST hour-adjustment never crosses a day boundary
    if (dial >= CLOCK_HOURS) {                      // Hours or above have changed
        prev_dst_status = dst_status;
        dst_status = calc_dow_and_dst();
        if (!IN_SETTING(selected_field)) {
            PIN_LED = dst_status;
            if (dst_status != prev_dst_status) {
                if (dst_status == 1) {
                    clock[CLOCK_HOURS]++;
                } else {
                    clock[CLOCK_HOURS]--;
                }
            }
        }
    }
}


// Timer 0 ISR

#pragma interrupt timer0_isr
void timer0_isr(void)
{
    static byte second_tick_count = 0;
    static word leap_second_count = 0;
    static byte button_tick_count = 0;
    static byte last_button_state = 0;
    static byte suppress_short_press = 0;
    byte current_button_state;
    byte button_action;
    byte second_tick_limit;

    // Start the ISR
    PIN_DEBUG = ~PIN_DEBUG;                         // "In ISR" inverse pulse
    INTCONbits.TMR0IF = 0;
    button_action = BA_NONE;

    // Determine the number of ticks in the second
    if (leap_second_count == LEAP_SEC_THROTTLE - 1) {
        second_tick_limit = F_TICK + SEC_TICK_MODIFIER;
    } else {
        second_tick_limit = F_TICK;
    }

    // Advance the time
    second_tick_count++;
    if (second_tick_count == second_tick_limit) {
        second_tick_count = 0;
        leap_second_count++;
        if (leap_second_count == LEAP_SEC_THROTTLE) {
            leap_second_count = 0;
        }
        isr_event = ISR_SECOND_PASSED;
        if (!sec_freeze) {
            advance_clock(FULL_CLOCK);
        }
    }

    // Determine the button action
    current_button_state = !PIN_BUTTON;
    if (current_button_state) {                     // Currently pressed
        if (!last_button_state) {                   // Just pressed
            if (!IN_SETTING(selected_field) && sec_freeze) {    // Unfreeze seconds immediately
                suppress_short_press = 1;           // Suppress short press action
                WriteTimer0(TIMER0_RELOAD);
                second_tick_count = 0;
                sec_freeze = 0;
                isr_event = ISR_SECONDS_UNFROZEN;
            }
        }
        if (button_tick_count < 255) {
            button_tick_count++;
        }
        if (button_tick_count == LONG_PRESS_TICK) {
            button_action = BA_LONG_PRESS;
        }
    } else {                                        // Currently not pressed
        if (last_button_state) {                    // Just released
            if (button_tick_count < LONG_PRESS_TICK) {
                button_action = BA_SHORT_PRESS;
            }
            button_tick_count = 0;
         }
    }
    last_button_state = current_button_state;

    // Interpret the button action
    if (button_action == BA_SHORT_PRESS) {
        if (!IN_SETTING(selected_field)) {
            if (!suppress_short_press) {
                isr_event = ISR_REGULAR_PRESS;
            }
            suppress_short_press = 0;
        } else {
            advance_clock(field_to_dial_lut[clock[CONFIG_DATE_FORMAT]][selected_field]);
            isr_event = ISR_SETTING_PRESS;
        }
    } else if (button_action == BA_LONG_PRESS) {
        selected_field++;                           // Advance to next field
        if (selected_field == 0) {
            isr_event = ISR_ENTER_SETTING;
        } else if (selected_field < NUM_CLOCK_FIELDS) {
            isr_event = ISR_CLOCK_SETTING;
        } else if (selected_field < NUM_ALL_FIELDS) {
            isr_event = ISR_CONFIG_SETTING;
        } else {
            selected_field = FIELD_NONE;            // Exit setting mode
            if (clock[CLOCK_DAY] >= month_lengths[clock[CLOCK_MONTH]]) {
                clock[CLOCK_DAY] = month_lengths[clock[CLOCK_MONTH]] - 1;
            }
            dst_status = calc_dow_and_dst();
            PIN_LED = dst_status;
            if (sec_freeze) {
                isr_event = ISR_SECONDS_FROZEN;
            } else {
                isr_event = ISR_EXIT_SETTING;
            }
        }
    }

    // Wrap up the ISR
    PIN_DEBUG = ~PIN_DEBUG;
}


// Reload Timer 0 before the compiler-generated ISR context save

void timer0_isr_preamble(void)
{
    _asm
        movlw   TIMER0_RELOAD_HI
        movwf   TMR0H,0
        movlw   TIMER0_RELOAD_LO
        movwf   TMR0L,0
        GOTO    timer0_isr
    _endasm
}


// Interrupt Vector

#pragma code high_vector = 0x08
void timer0_isr_vector(void)
{
    _asm GOTO timer0_isr_preamble _endasm
}
#pragma code
