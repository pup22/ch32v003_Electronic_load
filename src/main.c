/*
 * Индикатор электронной нагрузки: CH32V003 + INA226 + OLED SSD1306 (I2C), без кнопок.
 *
 * Показывает: напряжение, ток, мощность, ёмкость (мА·ч), энергию (Вт·ч), время работы.
 * Подключение (I2C1, общая шина для INA226 и дисплея):
 *     PC1 = SDA, PC2 = SCL   (подтяжки 4.7 кОм к питанию)
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include "utils.h"
#include "twi.h"
#include "ssd1306.h"
#include "ina226.h"

/* ========================================================================== */
/*                               НАСТРОЙКИ                                    */
/* ========================================================================== */

/* ---- I2C ---------------------------------------------------------------- */
#define I2C_SPEED_HZ            400000UL    // скорость шины, Гц

/* ---- INA226 ------------------------------------------------------------- */
#define INA226_ADDR             0x40        // 7-битный адрес (A0/A1 -> 0x40..0x4F)
#define SHUNT_UOHM              10000UL     // сопротивление шунта, мкОм (10000 = 10 мОм)
                                            // Макс. ток = 81.92 мВ / R (для 10 мОм = 8.19 А)
#define INA_AVG                 AVG16       // усреднение: AVG1, AVG4, AVG16, AVG64,
                                            //   AVG128, AVG256, AVG512, AVG1024
#define INA_VBUS_TIME           US1100      // время преобразования напряжения шины:
#define INA_SHUNT_TIME          US1100      //   и шунта: US140, US204, US332, US588,
                                            //   US1100, US2116, US4156, US8244
                                            // Период обновления = AVG * (VBUS + SHUNT),
                                            // сейчас: 16 * 2.2 мс = 35.2 мс

/* ---- Калибровка ------------------------------------------------------------ */
#define VOLTAGE_GAIN_PPM        1000000L    // множитель напряжения, ppm (1000000 = x1.0)
#define CURRENT_GAIN_PPM        1000000L    // множитель тока, ppm (подгонка под реальный шунт)
#define CURRENT_OFFSET_UA       0L          // нулевая поправка: вычитается из тока, мкА
#define CURRENT_INVERT          0           // 1 = поменять знак тока (если шунт включён наоборот)

/* ---- Дисплей SSD1306 128x64 ---------------------------------------------------- */
#define DISPLAY_ADDR            0x3C        // 7-битный адрес (0x3C или 0x3D)
#define DISPLAY_ROTATE_180      1           // 1 = повернуть изображение на 180 градусов
#define DISPLAY_CONTRAST        0xCF        // яркость 0x00..0xFF
#define DISPLAY_UPDATE_MS       250         // период обновления экрана, мс

/* ---- Счётчики (ёмкость, энергия, время) -------------------------------------- */
#define COUNT_THRESHOLD_UA      5000L       // ток >= порога = нагрузка включена, мкА (5 мА)
#define STOP_DELAY_MS           3000UL      // ток ниже порога дольше этого = тест завершён, мс
#define AUTO_RESET_ON_RESTART   1           // 1 = при новом включении нагрузки после
                                            //     завершения обнулить счётчики,
                                            // 0 = продолжить накопление
                                            // (при выключении питания счётчики обнуляются)

/* ---- Служебные ---------------------------------------------------------------- */
#define INA_POLL_MS             2           // период опроса флага готовности INA226, мс
#define INA_MAX_FAILURES        3           // ошибок I2C подряд до переинициализации
#define INA_RETRY_MS            500         // период повторных попыток инициализации, мс

/* ========================================================================== */
/*                            КОНЕЦ НАСТРОЕК                                  */
/* ========================================================================== */

typedef enum { ST_WAIT, ST_RUN, ST_DONE } state_t;

static state_t state = ST_WAIT;

static uint64_t accUAms = 0;    // накопленный заряд, мкА*мс
static uint64_t accUWms = 0;    // накопленная энергия, мкВт*мс
static uint32_t runMs = 0;      // время работы под нагрузкой, мс
static uint32_t idleMs = 0;     // сколько длится ток ниже порога, мс

static uint32_t lastSampleMs = 0;
static bool haveLast = false;

static uint32_t lastMilliVolts = 0;
static int32_t lastMicroAmps = 0;
static bool haveData = false;

/* ---- Форматирование -------------------------------------------------------- */

static char *putStr(char *d, const char *s) {
    while (*s)
        *d++ = *s++;
    *d = '\0';
    return d;
}

// Число с фиксированной точкой: value = целое, dec = знаков после запятой.
static char *putFixed(char *d, int32_t value, uint8_t dec) {
    char tmp[12];
    uint8_t n = 0;
    uint32_t u;

    if (value < 0) {
        *d++ = '-';
        u = (uint32_t)(-(value + 1)) + 1u;
    } else
        u = (uint32_t)value;
    do {
        tmp[n++] = '0' + (u % 10);
        u /= 10;
    } while (u || (n <= dec));
    while (n) {
        if (dec && (n == dec))
            *d++ = '.';
        *d++ = tmp[--n];
    }
    *d = '\0';
    return d;
}

static char *put2(char *d, uint32_t value) {
    *d++ = '0' + (value / 10) % 10;
    *d++ = '0' + value % 10;
    *d = '\0';
    return d;
}

static char *putTime(char *d, uint32_t ms) {
    uint32_t s = ms / 1000;
    uint32_t h = s / 3600;

    if (h < 100)
        d = put2(d, h);
    else
        d = putFixed(d, h, 0);
    *d++ = ':';
    d = put2(d, (s / 60) % 60);
    *d++ = ':';
    return put2(d, s % 60);
}

/* ---- Экран ------------------------------------------------------------------ */

static void showMessage(const char *line1, const char *line2) {
    screen_clear();
    screen_printstr_x2(line1, 0, 16, 1);
    screen_printstr_x2(line2, 0, 32, 1);
    ssd1306_flush(true);
}

static void draw(void) {
    static const char *const STATE_TEXT[] = { "WAIT", "RUN", "DONE" };

    char buf[24];
    char *s;
    int32_t milliAmps;
    uint32_t milliWatts;
    uint32_t tenthMilliAmpHours;
    uint32_t milliWattHours;
    const char *st = STATE_TEXT[state];

    // Округление мкА -> мА со знаком
    milliAmps = (lastMicroAmps >= 0) ? (lastMicroAmps + 500) / 1000 : (lastMicroAmps - 500) / 1000;
    milliWatts = (uint32_t)((uint64_t)lastMilliVolts * (uint32_t)labs(lastMicroAmps) / 1000000ULL);
    tenthMilliAmpHours = (uint32_t)(accUAms / 360000000ULL);    // 0.1 мА*ч
    milliWattHours = (uint32_t)(accUWms / 3600000000ULL);       // мВт*ч

    screen_clear();

    // Напряжение и ток крупным шрифтом
    s = putFixed(buf, (int32_t)lastMilliVolts, 3);
    putStr(s, " V");
    screen_printstr_x2(buf, 0, 0, 1);

    s = putFixed(buf, milliAmps, 3);
    putStr(s, " A");
    screen_printstr_x2(buf, 0, FONT_HEIGHT * 2, 1);

    // Остальное мелким шрифтом
    s = putStr(buf, "P: ");
    s = putFixed(s, (int32_t)milliWatts, 3);
    putStr(s, " W");
    screen_printstr(buf, 0, FONT_HEIGHT * 4, 1);

    s = putStr(buf, "C: ");
    s = putFixed(s, (int32_t)tenthMilliAmpHours, 1);
    putStr(s, " mAh");
    screen_printstr(buf, 0, FONT_HEIGHT * 5, 1);

    s = putStr(buf, "E: ");
    s = putFixed(s, (int32_t)milliWattHours, 3);
    putStr(s, " Wh");
    screen_printstr(buf, 0, FONT_HEIGHT * 6, 1);

    s = putStr(buf, "T: ");
    putTime(s, runMs);
    screen_printstr(buf, 0, FONT_HEIGHT * 7, 1);

    screen_printstr(st, SCREEN_WIDTH - font_strwidth(st, false), FONT_HEIGHT * 7, 1);

    ssd1306_flush(true);
}

/* ---- Измерения ---------------------------------------------------------------- */

static void clearCounters(void) {
    accUAms = 0;
    accUWms = 0;
    runMs = 0;
    idleMs = 0;
}

static void process(uint32_t now, int16_t shuntRaw, uint16_t busRaw) {
    uint32_t dt = haveLast ? (now - lastSampleMs) : 0;
    int64_t uA;
    uint32_t aUA, uW;
    bool active;

    lastSampleMs = now;
    haveLast = true;

    // Напряжение: LSB = 1.25 мВ
    lastMilliVolts = (uint32_t)(((uint64_t)busRaw * 5u * (uint32_t)VOLTAGE_GAIN_PPM + 2000000ULL) / 4000000ULL);

    // Ток: LSB шунта = 2.5 мкВ, I[мкА] = raw * 2.5 мкВ / R[Ом] = raw * 2500000 / R[мкОм]
    // (с поправкой CURRENT_GAIN_PPM: raw * 2500000 * GAIN / 1000000 / R = raw * 5 * GAIN / (2 * R))
    uA = (int64_t)shuntRaw * 5 * (int64_t)CURRENT_GAIN_PPM / (2 * (int64_t)SHUNT_UOHM);
#if CURRENT_INVERT
    uA = -uA;
#endif
    uA -= CURRENT_OFFSET_UA;
    lastMicroAmps = (int32_t)uA;
    haveData = true;

    aUA = (uint32_t)labs(lastMicroAmps);
    uW = (uint32_t)((uint64_t)lastMilliVolts * aUA / 1000ULL);
    active = aUA >= (uint32_t)COUNT_THRESHOLD_UA;

    if (active) {
        if (state != ST_RUN) {
#if AUTO_RESET_ON_RESTART
            if (state == ST_DONE)
                clearCounters();
#endif
            state = ST_RUN;
        }
        idleMs = 0;
        runMs += dt;
        accUAms += (uint64_t)aUA * dt;
        accUWms += (uint64_t)uW * dt;
    } else if (state == ST_RUN) {
        idleMs += dt;
        if (idleMs >= STOP_DELAY_MS)
            state = ST_DONE;
    }
}

static bool inaInit(void) {
    return ina226_begin(INA226_ADDR, INA_AVG, INA_VBUS_TIME, INA_SHUNT_TIME);
}

static void inaRecover(void) {
    do {
        showMessage("INA226", "not ready!");
        delay_ms(INA_RETRY_MS);
        TWI_Init(I2C_SPEED_HZ);
    } while (! inaInit());
    haveLast = false; // время простоя в ошибке не считаем
}

int main(void) {
    uint32_t lastDraw;
    uint8_t failures = 0;

    init_systick();
    TWI_Init(I2C_SPEED_HZ);
    delay_ms(100);

    while (! ssd1306_begin(DISPLAY_ADDR)) {
        delay_ms(INA_RETRY_MS);
        TWI_Init(I2C_SPEED_HZ);
    }
    ssd1306_flip(! DISPLAY_ROTATE_180);
    ssd1306_contrast(DISPLAY_CONTRAST);

    while (! inaInit()) {
        showMessage("INA226", "not ready!");
        delay_ms(INA_RETRY_MS);
        TWI_Init(I2C_SPEED_HZ);
    }
    showMessage("INA226", "OK");

    lastDraw = millis();

    while (1) {
        bool ready = false;
        bool ok = ina226_ready(&ready);

        if (ok && ready) {
            int16_t shuntRaw;
            uint16_t busRaw;

            if ((ok = ina226_read(&shuntRaw, &busRaw)))
                process(millis(), shuntRaw, busRaw);
        }
        if (ok)
            failures = 0;
        else if (++failures >= INA_MAX_FAILURES) {
            failures = 0;
            inaRecover();
            lastDraw = millis();
        }

        if (haveData && (millis() - lastDraw >= DISPLAY_UPDATE_MS)) {
            lastDraw = millis();
            draw();
        }

        delay_ms(INA_POLL_MS);
    }
}
