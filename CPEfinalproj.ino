
/*
 * Whitney Heit
 * Group 17
 */
struct ClockData
{
    unsigned char second;
    unsigned char minute;
    unsigned char hour;
    unsigned char day;
    unsigned char month;
    unsigned char year;
};

enum State
{
    OFF,
    IDLE,
    ACTIVE,
    ERROR
};

enum WaterPhase
{
    MONITORING,
    WATERING,
    SOAKING
};

bool rtc_read(ClockData &clock);
void changeState(State newState);

#define START_BUTTON PE4
#define RESET_BUTTON PA0
#define OFF_BUTTON PA1

#define YELLOW_LED PA2
#define GREEN_LED PA3
#define BLUE_LED PA4
#define RED_LED PA5

#define PUMP PA6
#define LED_MASK 0x3C

#define OLED_ADDR 0x3C
#define RTC_ADDR 0x68
const int DRY_ADC = 800;
const int WET_ADC = 280;

const int DRY_THRESHOLD = 20;
const int WET_THRESHOLD = 30;

const int MAX_CYCLES = 5;
const unsigned long WATER_TIME = 3000UL;
const unsigned long SOAK_TIME = 10000UL;
const unsigned long SENSOR_TIME = 1000UL;
const unsigned long LOG_TIME = 60000UL;

State state = OFF;
WaterPhase phase = MONITORING;

volatile bool startRequested = false;

bool pumpRunning = false;
bool wateringNeeded = false;
bool oledReady = false;

unsigned int rawADC = 0;

int moisture = 0;
int cycles = 0;

unsigned long sensorTimer = 0;
unsigned long logTimer = 0;
unsigned long pumpTimer = 0;
const char *fault = "";
unsigned char screen[1024];
unsigned char nextPage = 8;
void gpio_init()
{
     DDRA &= ~0x03;
    PORTA |= 0x03;
    PORTA &= ~0x7C;
    DDRA |= 0x7C;
    DDRE &= ~(1 << PE4);
    PORTE |= (1 << PE4);
}
void startISR()
{
    startRequested = true;
}
void adc_init()
{
    DDRF &= ~(1 << PF0);
    PORTF &= ~(1 << PF0);
    ADMUX = 0x40;
    ADCSRB = 0x00;
    ADCSRA = 0x87;
}

unsigned int adc_read()
{
    ADCSRA |= (1 << ADSC);

    while (ADCSRA & (1 << ADSC));

    return ADC;
}
void readMoisture()
{
    unsigned long sum = 0;
    for (int i = 0; i < 8; i++)
    {
        sum += adc_read();
    }

    rawADC = sum / 8;
    long percent =
        ((long)rawADC - DRY_ADC) * 100L
        / (WET_ADC - DRY_ADC);

    if (percent < 0)
        percent = 0;

    if (percent > 100)
        percent = 100;

    moisture = percent;
}
void uart_init()
{
    UCSR0A = 0x00;
    UBRR0H = 0;
    UBRR0L = 103;
    UCSR0B = (1 << TXEN0);
    UCSR0C = 0x06;
}
void uart_char(char c)
{
    while (!(UCSR0A & (1 << UDRE0)));

    UDR0 = c;
}

void uart_print(const char *text)
{
    while (*text)
    {
        uart_char(*text++);
    }
}

void uart_number(unsigned int number)
{
    if (number >= 10)
    {
        uart_number(number / 10);
    }

    uart_char('0' + number % 10);
}

void uart_twoDigits(unsigned int number)
{
    if (number < 10)
        uart_char('0');

    uart_number(number);
}
void twi_init()
{
    DDRD &= ~0x03;
    PORTD |= 0x03;
    TWSR = 0x00;
    TWBR = 72;

     TWCR = (1 << TWEN);
}
bool twi_wait()
{
    unsigned long start = millis();

    while (!(TWCR & (1 << TWINT)))
    {
        if (millis() - start >= 10)
        {
            TWCR = 0;
            TWCR = (1 << TWEN);

            return false;
        }
    }

    return true;
}
bool twi_start(unsigned char address)
{
    TWCR = (1 << TWINT)
         | (1 << TWSTA)
         | (1 << TWEN);

    if (!twi_wait())
        return false;

    unsigned char status = TWSR & 0xF8;

    if (status != 0x08 && status != 0x10)
        return false;

    TWDR = address;

    TWCR = (1 << TWINT)
         | (1 << TWEN);

    if (!twi_wait())
        return false;

    status = TWSR & 0xF8;

    if (address & 1)
        return status == 0x40;

    return status == 0x18;
}
bool twi_write(unsigned char data)
{
    TWDR = data;

    TWCR = (1 << TWINT)
         | (1 << TWEN);

    if (!twi_wait())
        return false;

    return (TWSR & 0xF8) == 0x28;
}
bool twi_read(bool acknowledge,
              unsigned char &data)
{
    unsigned char control =
        (1 << TWINT) | (1 << TWEN);

    if (acknowledge)
    {
        control |= (1 << TWEA);
    }

    TWCR = control;

    if (!twi_wait())
        return false;

    unsigned char status = TWSR & 0xF8;

    if (acknowledge && status != 0x50)
        return false;

    if (!acknowledge && status != 0x58)
        return false;

    data = TWDR;

    return true;
}

void twi_stop()
{
    TWCR = (1 << TWINT)
         | (1 << TWEN)
         | (1 << TWSTO);

    unsigned long start = millis();

    while (TWCR & (1 << TWSTO))
    {
        if (millis() - start >= 10)
        {
            TWCR = 0;
            TWCR = (1 << TWEN);

            break;
        }
    }
}
unsigned char bcdToDecimal(unsigned char value)
{
    return (value >> 4) * 10
         + (value & 0x0F);
}

unsigned char decimalToBCD(unsigned char value)
{
    return ((value / 10) << 4)
         | (value % 10);
}
bool rtc_read(ClockData &clock)
{
    unsigned char data[7];

    bool ok = twi_start(RTC_ADDR << 1);

    if (ok)
        ok = twi_write(0x00);

    if (ok)
        ok = twi_start((RTC_ADDR << 1) | 1);

    for (int i = 0; i < 7 && ok; i++)
    {
        ok = twi_read(i < 6, data[i]);
    }

    twi_stop();

    if (!ok)
        return false;
    if (data[0] & 0x80)
        return false;

    clock.second =
        bcdToDecimal(data[0] & 0x7F);

    clock.minute =
        bcdToDecimal(data[1] & 0x7F);

    if (data[2] & 0x40)
    {
        clock.hour =
            bcdToDecimal(data[2] & 0x1F) % 12;

        if (data[2] & 0x20)
            clock.hour += 12;
    }
    else
    {
        clock.hour =
            bcdToDecimal(data[2] & 0x3F);
    }

    clock.day =
        bcdToDecimal(data[4] & 0x3F);

    clock.month =
        bcdToDecimal(data[5] & 0x1F);

    clock.year =
        bcdToDecimal(data[6]);

    return clock.second < 60
        && clock.minute < 60
        && clock.hour < 24
        && clock.day >= 1
        && clock.day <= 31
        && clock.month >= 1
        && clock.month <= 12;
}
bool rtc_set(unsigned char second,
             unsigned char minute,
             unsigned char hour,
             unsigned char weekday,
             unsigned char day,
             unsigned char month,
             unsigned char year)
{
    unsigned char values[7] =
    {
        second,
        minute,
        hour,
        weekday,
        day,
        month,
        year
    };

    bool ok = twi_start(RTC_ADDR << 1);

    if (ok)
        ok = twi_write(0x00);

    for (int i = 0; i < 7 && ok; i++)
    {
        ok = twi_write(decimalToBCD(values[i]));
    }

    twi_stop();

    return ok;
}
void printTimestamp()
{
    ClockData clock;

    if (!rtc_read(clock))
    {
        uart_print("[RTC NOT SET] ");
        return;
    }

    uart_char('[');

    uart_twoDigits(clock.month);
    uart_char('/');

    uart_twoDigits(clock.day);
    uart_char('/');

    uart_number(2000 + clock.year);
    uart_char(' ');

    uart_twoDigits(clock.hour);
    uart_char(':');

    uart_twoDigits(clock.minute);
    uart_char(':');

    uart_twoDigits(clock.second);

    uart_print("] ");
}
const unsigned char font[36][5] =
{

    {0x3E,0x51,0x49,0x45,0x3E},
    {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},
    {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E},

    {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43}
};
bool oled_command(unsigned char command)
{
    bool ok = twi_start(OLED_ADDR << 1);

    if (ok)
        ok = twi_write(0x00);

    if (ok)
        ok = twi_write(command);

    twi_stop();

    return ok;
}
bool oled_init()
{
    // SSD1306 128 x 64 display

    const unsigned char commands[] =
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

    bool ok = twi_start(OLED_ADDR << 1);

    if (ok)
        ok = twi_write(0x00);

    for (unsigned int i = 0;
         i < sizeof(commands) && ok;
         i++)
    {
        ok = twi_write(commands[i]);
    }

    twi_stop();

    return ok;
}
void oled_clear()
{
    for (int i = 0; i < 1024; i++)
    {
        screen[i] = 0;
    }
}
void oled_character(unsigned char page,
                    unsigned char column,
                    char character)
{
    if (page > 7 || column > 122)
        return;

    int index = -1;

    if (character >= '0' && character <= '9')
        index = character - '0';

    if (character >= 'A' && character <= 'Z')
        index = character - 'A' + 10;

    const unsigned char colon[5] =
    {
        0x00,0x36,0x36,0x00,0x00
    };

    const unsigned char percent[5] =
    {
        0x63,0x13,0x08,0x64,0x63
    };

    for (int i = 0; i < 5; i++)
    {
        unsigned char value = 0;

        if (index >= 0)
            value = font[index][i];

        else if (character == ':')
            value = colon[i];

        else if (character == '%')
            value = percent[i];

        else if (character == '-')
            value = 0x08;

        screen[page * 128 + column + i] =
            value;
    }

    screen[page * 128 + column + 5] = 0;
}
void oled_text(unsigned char page,
               unsigned char column,
               const char *text)
{
    while (*text && column <= 122)
    {
        oled_character(page, column, *text);

        text++;

        column += 6;
    }
}
void oled_number(unsigned char page,
                 unsigned char column,
                 unsigned int number)
{
    char digits[6];

    int count = 0;

    do
    {
        digits[count++] = '0' + number % 10;

        number /= 10;
    }
    while (number > 0 && count < 5);

    while (count > 0)
    {
        oled_character(
            page,
            column,
            digits[--count]
        );

        column += 6;
    }
}

void oled_twoDigits(unsigned char page,
                    unsigned char column,
                    unsigned char number)
{
    oled_character(
        page,
        column,
        '0' + number / 10
    );

    oled_character(
        page,
        column + 6,
        '0' + number % 10
    );
}
bool oled_sendPage(unsigned char page)
{
    if (!oled_command(0xB0 | page))
        return false;

    if (!oled_command(0x00))
        return false;

    if (!oled_command(0x10))
        return false;

    bool ok = twi_start(OLED_ADDR << 1);

    if (ok)
        ok = twi_write(0x40);

    for (int i = 0; i < 128 && ok; i++)
    {
        ok = twi_write(screen[page * 128 + i]);
    }

    twi_stop();

    return ok;
}
void pumpOn()
{
    PORTA |= (1 << PUMP);

    pumpRunning = true;
}

void pumpOff()
{
    PORTA &= ~(1 << PUMP);

    pumpRunning = false;
}
const char *stateName()
{
    switch (state)
    {
        case OFF:
            return "OFF";

        case IDLE:
            return "IDLE";

        case ACTIVE:
            return "ACTIVE";

        case ERROR:
            return "ERROR";
    }

    return "UNKNOWN";
}
void updateLEDs()
{
    PORTA &= ~LED_MASK;

    switch (state)
    {
        case OFF:

            PORTA |= (1 << YELLOW_LED);

            break;

        case IDLE:

            PORTA |= (1 << GREEN_LED);

            break;

        case ACTIVE:

            PORTA |= (1 << BLUE_LED);

            break;

        case ERROR:

            PORTA |= (1 << RED_LED);

            break;
    }
}
void updateDisplay()
{
    if (!oledReady)
        return;

    oled_clear();

    oled_text(0, 0, "PLANT WATERING");

    oled_text(2, 0, "STATE:");
    oled_text(2, 42, stateName());

    oled_text(3, 0, "MOISTURE:");
    oled_number(3, 60, moisture);
    oled_text(3, 84, "%");

    oled_text(4, 0, "ADC:");
    oled_number(4, 30, rawADC);

    oled_text(5, 0, "PUMP:");

    if (pumpRunning)
    {
        oled_text(5, 36, "ON");
    }
    else
    {
        oled_text(5, 36, "OFF");
    }
    int barWidth = moisture * 126L / 100;

    for (int i = 0; i < 128; i++)
    {
        if (i == 0 || i == 127)
        {
            screen[128 + i] = 0xFF;
        }
        else if (i <= barWidth)
        {
            screen[128 + i] = 0xFF;
        }
        else
        {
            screen[128 + i] = 0x81;
        }
    }
    if (state == ERROR)
    {
        oled_text(7, 0, fault);
    }
    else
    {
        ClockData clock;

        if (rtc_read(clock))
        {
            oled_text(7, 0, "TIME:");

            oled_twoDigits(
                7, 36, clock.hour
            );

            oled_text(7, 48, ":");

            oled_twoDigits(
                7, 54, clock.minute
            );

            oled_text(7, 66, ":");

            oled_twoDigits(
                7, 72, clock.second
            );
        }
        else
        {
            oled_text(7, 0, "RTC NOT SET");
        }
    }

    nextPage = 0;
}
void serviceDisplay()
{
    if (oledReady && nextPage < 8)
    {
        if (!oled_sendPage(nextPage))
        {
            oledReady = false;

            uart_print(
                "OLED communication error\r\n"
            );
        }

        nextPage++;
    }
}

void logData()
{
    printTimestamp();

    uart_print("State: ");
    uart_print(stateName());

    uart_print(" | ADC: ");
    uart_number(rawADC);

    uart_print(" | Moisture: ");
    uart_number(moisture);
    uart_print("%");

    uart_print(" | Pump: ");

    if (pumpRunning)
    {
        uart_print("ON");
    }
    else
    {
        uart_print("OFF");
    }

    uart_print(" | Cycles: ");
    uart_number(cycles);

    if (state == ERROR)
    {
        uart_print(" | Error: ");
        uart_print(fault);
    }

    uart_print("\r\n");
}

void changeState(State newState)
{
    pumpOff();
    detachInterrupt(digitalPinToInterrupt(2));

    startRequested = false;

    state = newState;

    phase = MONITORING;
    wateringNeeded = false;
    cycles = 0;
    if (state == IDLE)
    {
        EIFR = (1 << INTF4);

        attachInterrupt(
            digitalPinToInterrupt(2),
            startISR,
            FALLING
        );
    }

    updateLEDs();

    readMoisture();

    updateDisplay();

    logData();

    sensorTimer = millis();
    logTimer = millis();
}
void enterError(const char *message)
{
    fault = message;

    changeState(ERROR);
}

void checkButtons()
{
    static bool resetHandled = false;
    static bool resetPrevious = false;

    static unsigned long resetTimer = 0;

    bool offPressed =
        !(PINA & (1 << OFF_BUTTON));

    bool resetPressed =
        !(PINA & (1 << RESET_BUTTON));
    if (offPressed)
    {
        pumpOff();

        if (state != OFF)
        {
            changeState(OFF);
        }

        resetHandled = resetPressed;
        resetPrevious = resetPressed;
        resetTimer = millis();

        return;
    }
    if (resetPressed != resetPrevious)
    {
        resetPrevious = resetPressed;

        resetTimer = millis();
    }

    if (!resetPressed)
    {
        resetHandled = false;
    }

    if (resetPressed
        && !resetHandled
        && millis() - resetTimer >= 50)
    {
        resetHandled = true;

        fault = "";

        changeState(IDLE);
    }
    if (startRequested)
    {
        startRequested = false;

        if (state == IDLE)
        {
            changeState(ACTIVE);
        }
    }
}
void automaticWatering()
{
    unsigned long now = millis();
    if (rawADC <= 5 || rawADC >= 1018)
    {
        enterError("SENSOR FAULT");

        return;
    }

    switch (phase)
    {
        case MONITORING:

            if (moisture < DRY_THRESHOLD)
            {
                wateringNeeded = true;
            }

            if (moisture >= WET_THRESHOLD)
            {
                wateringNeeded = false;
                cycles = 0;
            }

            if (wateringNeeded)
            {
                if (cycles >= MAX_CYCLES)
                {
                    enterError("WATERING FAILED");

                    return;
                }
                pumpOn();

                cycles++;

                pumpTimer = millis();

                phase = WATERING;

                updateDisplay();

                logData();
            }

            break;
        case WATERING:

            if (now - pumpTimer >= WATER_TIME
                || moisture >= WET_THRESHOLD)
            {
                pumpOff();

                pumpTimer = millis();

                phase = SOAKING;

                updateDisplay();

                logData();
            }

            break;
        case SOAKING:

            if (now - pumpTimer >= SOAK_TIME)
            {
                readMoisture();

                if (moisture >= WET_THRESHOLD)
                {
                    wateringNeeded = false;
                    cycles = 0;
                }

                phase = MONITORING;

                updateDisplay();

                logData();
            }

            break;
    }
}
void setup()
{
    gpio_init();

    adc_init();

    uart_init();

    twi_init();

    pumpOff();
    oledReady = oled_init();


rtc_set(57, 17, 7, Sunday, 13, 12, 2026);


 rtc_set(0, 30, 12, 7, 12, 12, 26);

    uart_print("\r\n");

    uart_print(
        "================================\r\n"
    );

    uart_print(
        "AUTOMATED PLANT WATERING SYSTEM\r\n"
    );

    uart_print(
        "================================\r\n"
    );

    if (!oledReady)
    {
        uart_print(
            "OLED initialization failed\r\n"
        );
    }

    ClockData clock;

    if (!rtc_read(clock))
    {
        uart_print(
            "RTC not set or unavailable\r\n"
        );
    }

    uart_print(
        "Press RESET to enter IDLE\r\n"
    );

    uart_print(
        "Press START to activate\r\n"
    );

    uart_print(
        "Press OFF to stop\r\n"
    );
    changeState(OFF);
}
void loop()
{
    checkButtons();

    unsigned long now = millis();
    if (pumpRunning &&
        now - pumpTimer >= WATER_TIME)
    {
        pumpOff();

        pumpTimer = millis();

        phase = SOAKING;

        updateDisplay();

        logData();
    }
    if (now - sensorTimer >= SENSOR_TIME)
    {
        sensorTimer = now;

        readMoisture();

        updateDisplay();
    }
    checkButtons();
    switch (state)
    {
        case OFF:

            pumpOff();

            break;

        case IDLE:

            pumpOff();

            break;

        case ACTIVE:

            automaticWatering();

            break;

        case ERROR:

            pumpOff();

            break;
    }
    if (state == IDLE || state == ACTIVE)
    {
        if (millis() - logTimer >= LOG_TIME)
        {
            logTimer = millis();

            logData();
        }
    }
    serviceDisplay();
}
