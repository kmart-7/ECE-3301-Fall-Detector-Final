#include <xc.h>
#include <stdint.h>
#include <stdio.h>

// ==================================================
// CONFIGURATION
// ==================================================

#pragma config FOSC = INTIO67
#pragma config PLLCFG = OFF
#pragma config WDTEN = OFF
#pragma config LVP = ON
#pragma config XINST = OFF

#define _XTAL_FREQ 16000000

// I2C device addresses
#define MPU_ADDR   0x68
#define OLED_ADDR  0x3C

// Hardware assignments
#define BUZZER      LATDbits.LATD1
#define LED_NORMAL  LATAbits.LATA4
#define LED_FREE    LATAbits.LATA5
#define LED_FALL    LATAbits.LATA6
#define LED_ERROR   LATAbits.LATA7
#define BUTTON      PORTBbits.RB4

// Thresholds in hundredths of g
#define FREEFALL_THRESHOLD  50
#define IMPACT_THRESHOLD   250

#define FREEFALL_MIN_MS     40
#define IMPACT_WINDOW_MS  1000

// ==================================================
// SYSTEM STATES
// ==================================================

typedef enum
{
    MONITORING,
    FREEFALL,
    FALL_DETECTED,
    SENSOR_ERROR
} SystemState;

SystemState state = MONITORING;

// Acceleration in hundredths of g
volatile int16_t ax, ay, az;

// Angular velocity in degrees/second
volatile int16_t gx, gy, gz;

volatile uint16_t total_accel;
volatile uint16_t total_gyro;
volatile uint16_t peak_accel;

uint8_t oled_ok = 0;

uint32_t milliseconds = 0;
uint32_t freefall_start = 0;

uint8_t low_accel = 0;

// ==================================================
// I2C DRIVER
// ==================================================

void I2C_Init(void)
{
    ANSELC = 0x00;

    TRISCbits.TRISC3 = 1;
    TRISCbits.TRISC4 = 1;

    SSP1CON1 = 0x00;
    SSP1CON2 = 0x00;
    SSP1CON3 = 0x00;

    SSP1STAT = 0x80;

    SSP1ADD = 39;       // 100 kHz

    SSP1CON1 = 0x28;
}

uint8_t I2C_Wait(void)
{
    for (uint16_t i = 0; i < 2000; i++)
    {
        if (PIR2bits.BCL1IF)
            return 0;

        if (PIR1bits.SSP1IF)
            return 1;

        __delay_us(10);
    }

    return 0;
}

uint8_t I2C_Start(void)
{
    PIR1bits.SSP1IF = 0;
    PIR2bits.BCL1IF = 0;

    SSP1CON2bits.SEN = 1;

    return I2C_Wait();
}

uint8_t I2C_Restart(void)
{
    PIR1bits.SSP1IF = 0;

    SSP1CON2bits.RSEN = 1;

    return I2C_Wait();
}

uint8_t I2C_Stop(void)
{
    PIR1bits.SSP1IF = 0;

    SSP1CON2bits.PEN = 1;

    return I2C_Wait();
}

uint8_t I2C_Write(uint8_t data)
{
    PIR1bits.SSP1IF = 0;
    SSP1CON1bits.WCOL = 0;

    SSP1BUF = data;

    if (SSP1CON1bits.WCOL)
        return 0;

    if (!I2C_Wait())
        return 0;

    return !SSP1CON2bits.ACKSTAT;
}

uint8_t I2C_Read(uint8_t *data, uint8_t nack)
{
    PIR1bits.SSP1IF = 0;

    SSP1CON2bits.RCEN = 1;

    if (!I2C_Wait())
        return 0;

    *data = SSP1BUF;

    PIR1bits.SSP1IF = 0;

    SSP1CON2bits.ACKDT = nack;
    SSP1CON2bits.ACKEN = 1;

    return I2C_Wait();
}

uint8_t I2C_BlockWrite(uint8_t address,
                       uint8_t control,
                       const uint8_t *data,
                       uint8_t length)
{
    if (!I2C_Start())
        return 0;

    if (!I2C_Write(address << 1) ||
        !I2C_Write(control))
    {
        I2C_Stop();
        return 0;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        if (!I2C_Write(data[i]))
        {
            I2C_Stop();
            return 0;
        }
    }

    return I2C_Stop();
}

// ==================================================
// MPU6050 DRIVER
// ==================================================

uint8_t MPU_Write(uint8_t reg, uint8_t data)
{
    return I2C_BlockWrite(MPU_ADDR, reg, &data, 1);
}

uint8_t MPU_Read(uint8_t reg,
                 uint8_t *data,
                 uint8_t length)
{
    if (!I2C_Start())
        return 0;

    if (!I2C_Write(MPU_ADDR << 1) ||
        !I2C_Write(reg) ||
        !I2C_Restart() ||
        !I2C_Write((MPU_ADDR << 1) | 1))
    {
        I2C_Stop();
        return 0;
    }

    for (uint8_t i = 0; i < length; i++)
    {
        if (!I2C_Read(&data[i], i == length - 1))
        {
            I2C_Stop();
            return 0;
        }
    }

    return I2C_Stop();
}

uint8_t MPU_Init(void)
{
    uint8_t id;

    if (!MPU_Read(0x75, &id, 1))
        return 0;

    if (id != 0x68)
        return 0;

    // Wake up sensor
    if (!MPU_Write(0x6B, 0x01))
        return 0;

    __delay_ms(100);

    // Digital low-pass filter
    if (!MPU_Write(0x1A, 0x03))
        return 0;

    // Sample rate: 100 Hz
    if (!MPU_Write(0x19, 0x09))
        return 0;

    // Accelerometer range: +/- 8g
    if (!MPU_Write(0x1C, 0x10))
        return 0;

    // Gyroscope range: +/- 500 degrees/sec
    if (!MPU_Write(0x1B, 0x08))
        return 0;

    return 1;
}

int16_t CombineBytes(uint8_t high, uint8_t low)
{
    return (int16_t)(((uint16_t)high << 8) | low);
}

// Integer square root
uint16_t IntegerSqrt(uint32_t value)
{
    uint32_t result = 0;
    uint32_t bit = 1UL << 30;

    while (bit > value)
        bit >>= 2;

    while (bit != 0)
    {
        if (value >= result + bit)
        {
            value -= result + bit;
            result = (result >> 1) + bit;
        }
        else
        {
            result >>= 1;
        }

        bit >>= 2;
    }

    return (uint16_t)result;
}

uint16_t Magnitude(int16_t x, int16_t y, int16_t z)
{
    uint32_t sum;

    sum = (int32_t)x * x;
    sum += (int32_t)y * y;
    sum += (int32_t)z * z;

    return IntegerSqrt(sum);
}

uint8_t MPU_Update(void)
{
    uint8_t data[14];

    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    if (!MPU_Read(0x3B, data, 14))
        return 0;

    raw_ax = CombineBytes(data[0], data[1]);
    raw_ay = CombineBytes(data[2], data[3]);
    raw_az = CombineBytes(data[4], data[5]);

    raw_gx = CombineBytes(data[8], data[9]);
    raw_gy = CombineBytes(data[10], data[11]);
    raw_gz = CombineBytes(data[12], data[13]);

    // +/- 8g: 4096 counts per g
    ax = (int32_t)raw_ax * 100 / 4096;
    ay = (int32_t)raw_ay * 100 / 4096;
    az = (int32_t)raw_az * 100 / 4096;

    // +/- 500 dps: 65.5 counts per dps
    gx = (int32_t)raw_gx * 2 / 131;
    gy = (int32_t)raw_gy * 2 / 131;
    gz = (int32_t)raw_gz * 2 / 131;

    total_accel = Magnitude(ax, ay, az);
    total_gyro = Magnitude(gx, gy, gz);

    if (total_accel > peak_accel)
        peak_accel = total_accel;

    return 1;
}

// ==================================================
// SSD1306 OLED FONT
// ==================================================

const uint8_t font[59][5] =
{
    {0,0,0,0,0},              // Space
    {0,0,0x5F,0,0},           // !
    {0,7,0,7,0},              // "
    {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},
    {0x23,0x13,8,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50},
    {0,5,3,0,0},
    {0,0x1C,0x22,0x41,0},
    {0,0x41,0x22,0x1C,0},
    {0x14,8,0x3E,8,0x14},
    {8,8,0x3E,8,8},          // +
    {0,0x50,0x30,0,0},
    {8,8,8,8,8},              // -
    {0,0x60,0x60,0,0},       // .
    {0x20,0x10,8,4,2},

    {0x3E,0x51,0x49,0x45,0x3E}, // 0
    {0,0x42,0x7F,0x40,0},       // 1
    {0x42,0x61,0x51,0x49,0x46}, // 2
    {0x21,0x41,0x45,0x4B,0x31}, // 3
    {0x18,0x14,0x12,0x7F,0x10}, // 4
    {0x27,0x45,0x45,0x45,0x39}, // 5
    {0x3C,0x4A,0x49,0x49,0x30}, // 6
    {1,0x71,9,5,3},             // 7
    {0x36,0x49,0x49,0x49,0x36}, // 8
    {6,0x49,0x49,0x29,0x1E},    // 9

    {0,0x36,0x36,0,0},         // :
    {0,0x56,0x36,0,0},
    {8,0x14,0x22,0x41,0},
    {0x14,0x14,0x14,0x14,0x14},
    {0,0x41,0x22,0x14,8},
    {2,1,0x51,9,6},
    {0x32,0x49,0x79,0x41,0x3E},

    {0x7E,0x11,0x11,0x11,0x7E}, // A
    {0x7F,0x49,0x49,0x49,0x36}, // B
    {0x3E,0x41,0x41,0x41,0x22}, // C
    {0x7F,0x41,0x41,0x22,0x1C}, // D
    {0x7F,0x49,0x49,0x49,0x41}, // E
    {0x7F,9,9,9,1},             // F
    {0x3E,0x41,0x49,0x49,0x7A}, // G
    {0x7F,8,8,8,0x7F},          // H
    {0,0x41,0x7F,0x41,0},       // I
    {0x20,0x40,0x41,0x3F,1},    // J
    {0x7F,8,0x14,0x22,0x41},    // K
    {0x7F,0x40,0x40,0x40,0x40}, // L
    {0x7F,2,0x0C,2,0x7F},       // M
    {0x7F,4,8,0x10,0x7F},       // N
    {0x3E,0x41,0x41,0x41,0x3E}, // O
    {0x7F,9,9,9,6},             // P
    {0x3E,0x41,0x51,0x21,0x5E}, // Q
    {0x7F,9,0x19,0x29,0x46},    // R
    {0x46,0x49,0x49,0x49,0x31}, // S
    {1,1,0x7F,1,1},             // T
    {0x3F,0x40,0x40,0x40,0x3F}, // U
    {0x1F,0x20,0x40,0x20,0x1F}, // V
    {0x3F,0x40,0x38,0x40,0x3F}, // W
    {0x63,0x14,8,0x14,0x63},    // X
    {7,8,0x70,8,7},             // Y
    {0x61,0x51,0x49,0x45,0x43}  // Z
};

// ==================================================
// OLED DRIVER
// ==================================================

uint8_t OLED_Init(void)
{
    const uint8_t init[] =
    {
        0xAE,
        0xD5, 0x80,
        0xA8, 0x3F,
        0xD3, 0x00,
        0x40,
        0x8D, 0x14,
        0x20, 0x02,
        0xA1,
        0xC8,
        0xDA, 0x12,
        0x81, 0x7F,
        0xD9, 0xF1,
        0xDB, 0x40,
        0xA4,
        0xA6,
        0x2E,
        0xAF
    };

    return I2C_BlockWrite(
        OLED_ADDR, 0x00, init, sizeof(init)
    );
}

uint8_t OLED_Line(uint8_t page, const char *text)
{
    uint8_t commands[3];
    uint8_t buffer[128];
    uint8_t index = 0;
    uint8_t finished = 0;

    commands[0] = 0xB0 | page;
    commands[1] = 0x00;
    commands[2] = 0x10;

    if (!I2C_BlockWrite(
        OLED_ADDR, 0x00, commands, 3))
        return 0;

    for (uint8_t i = 0; i < 21; i++)
    {
        char c = ' ';

        if (!finished)
        {
            if (*text == '\0')
                finished = 1;
            else
                c = *text++;
        }

        if (c < 32 || c > 90)
            c = ' ';

        for (uint8_t j = 0; j < 5; j++)
            buffer[index++] = font[c - 32][j];

        buffer[index++] = 0;
    }

    buffer[126] = 0;
    buffer[127] = 0;

    return I2C_BlockWrite(
        OLED_ADDR, 0x40, buffer, 128
    );
}

void OLED_Clear(void)
{
    for (uint8_t page = 0; page < 8; page++)
    {
        if (!OLED_Line(page, ""))
        {
            oled_ok = 0;
            return;
        }
    }
}

// ==================================================
// TIMER1 - ELAPSED TIME
// ==================================================

void Timer_Init(void)
{
    T1CON = 0x32;

    TMR1H = 0;
    TMR1L = 0;

    T1CONbits.TMR1ON = 1;
}

void UpdateTime(void)
{
    static uint16_t previous = 0;
    static uint16_t remainder = 0;

    uint8_t low = TMR1L;
    uint8_t high = TMR1H;

    uint16_t now =
        ((uint16_t)high << 8) | low;

    uint16_t elapsed = now - previous;

    previous = now;

    uint32_t ticks =
        (uint32_t)elapsed + remainder;

    // Timer tick = 2 microseconds
    milliseconds += ticks / 500;
    remainder = ticks % 500;
}

// ==================================================
// FALL DETECTION STATE MACHINE
// ==================================================

void FallDetection(void)
{
    if (state == MONITORING)
    {
        if (total_accel < FREEFALL_THRESHOLD)
        {
            if (!low_accel)
            {
                low_accel = 1;
                freefall_start = milliseconds;
            }

            if (milliseconds - freefall_start
                >= FREEFALL_MIN_MS)
            {
                state = FREEFALL;
            }
        }
        else
        {
            low_accel = 0;
        }
    }

    else if (state == FREEFALL)
    {
        if (milliseconds - freefall_start
            > IMPACT_WINDOW_MS)
        {
            state = MONITORING;
            low_accel = 0;
        }

        else if (total_accel >= IMPACT_THRESHOLD)
        {
            state = FALL_DETECTED;
        }
    }
}

// ==================================================
// BUTTON AND ALARM
// ==================================================

void ResetAlarm(void)
{
    if (state != SENSOR_ERROR)
    {
        state = MONITORING;
        peak_accel = total_accel;
        low_accel = 0;
    }

    BUZZER = 0;
}

void UpdateButton(void)
{
    static uint8_t count = 0;
    static uint8_t handled = 0;

    if (BUTTON == 0)
    {
        if (count < 3)
            count++;

        if (count >= 3 && !handled)
        {
            ResetAlarm();
            handled = 1;
        }
    }
    else
    {
        count = 0;
        handled = 0;
    }
}

void UpdateOutputs(void)
{
    LED_NORMAL = (state == MONITORING);
    LED_FREE = (state == FREEFALL);
    LED_FALL = (state == FALL_DETECTED);

    LED_ERROR =
        (state == SENSOR_ERROR || !oled_ok);

    BUZZER = (state == FALL_DETECTED);
}

// ==================================================
// OLED DASHBOARD
// ==================================================

void FormatAccel(char *buffer,
                 const char *label,
                 int16_t value)
{
    char sign = '+';

    if (value < 0)
    {
        sign = '-';
        value = -value;
    }

    sprintf(buffer, "%s:%c%d.%02dG",
            label,
            sign,
            value / 100,
            value % 100);
}

void UpdateDisplay(void)
{
    static uint8_t page = 0;
    char text[24];

    if (!oled_ok)
        return;

    switch (page)
    {
        case 0:
            sprintf(text, "FALL DETECTION");
            break;

        case 1:
            FormatAccel(text, "AX", ax);
            break;

        case 2:
            FormatAccel(text, "AY", ay);
            break;

        case 3:
            FormatAccel(text, "AZ", az);
            break;

        case 4:
            sprintf(text, "TOTAL:%u.%02uG",
                    total_accel / 100,
                    total_accel % 100);
            break;

        case 5:
            sprintf(text, "GYRO:%u DPS",
                    total_gyro);
            break;

        case 6:
            sprintf(text, "PEAK:%u.%02uG",
                    peak_accel / 100,
                    peak_accel % 100);
            break;

        case 7:

            switch (state)
            {
                case MONITORING:
                    sprintf(text, "MONITORING");
                    break;

                case FREEFALL:
                    sprintf(text, "FREE FALL");
                    break;

                case FALL_DETECTED:
                    sprintf(text, "FALL DETECTED!");
                    break;

                default:
                    sprintf(text, "SENSOR ERROR");
                    break;
            }

            break;
    }

    if (!OLED_Line(page, text))
    {
        oled_ok = 0;
        return;
    }

    page++;

    if (page >= 8)
        page = 0;
}

// ==================================================
// HARDWARE INITIALIZATION
// ==================================================

void Hardware_Init(void)
{
    OSCCON = 0x72;

    ANSELA = 0x00;
    ANSELB = 0x00;
    ANSELC = 0x00;
    ANSELD = 0x00;

    LATA = 0x00;

    TRISAbits.TRISA4 = 0;
    TRISAbits.TRISA5 = 0;
    TRISAbits.TRISA6 = 0;
    TRISAbits.TRISA7 = 0;

    BUZZER = 0;
    TRISDbits.TRISD1 = 0;

    // S1 button
    TRISBbits.TRISB4 = 1;
    WPUBbits.WPUB4 = 1;
    INTCON2bits.RBPU = 0;

    I2C_Init();
}

// ==================================================
// MAIN PROGRAM
// ==================================================

void main(void)
{
    uint32_t last_display = 0;

    Hardware_Init();

    __delay_ms(200);

    // Initialize OLED
    oled_ok = OLED_Init();

    if (oled_ok)
        OLED_Clear();

    // Initialize MPU6050
    if (!MPU_Init())
        state = SENSOR_ERROR;

    Timer_Init();

    while (1)
    {
        UpdateTime();

        if (state != SENSOR_ERROR)
        {
            if (MPU_Update())
            {
                FallDetection();
            }
            else
            {
                // Preserve an existing fall alarm
                if (state != FALL_DETECTED)
                    state = SENSOR_ERROR;
                else
                    LED_ERROR = 1;
            }
        }

        UpdateButton();
        UpdateOutputs();

        UpdateTime();

        // Refresh OLED one line at a time
        if (milliseconds - last_display >= 40)
        {
            last_display = milliseconds;

            UpdateDisplay();
            UpdateTime();
        }

        __delay_ms(10);
    }
}


