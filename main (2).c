/*
 * Accident detection system - STM32F4 (HAL, Keil uVision)
 * MPU6050 + HMC5883L/QMC5883L + NEO GPS + Bluetooth (HC-05) + OLED 0.96" + SD card
 *
 * SINGLE FILE: includes its own SD-card SPI driver (FatFs diskio functions).
 *   -> Exclude diskio.c from the build (keep diskio.h).
 *   -> Remove from stm32f4xx_it.c: SysTick_Handler, USART1_IRQHandler.
 *   -> Remove from stm32f4xx_hal_msp.c (if present): HAL_UART_MspInit,
 *      HAL_I2C_MspInit, HAL_SPI_MspInit.
 *
 * BLUETOOTH: sent by POLLING (no USART2 interrupt needed). Messages go into a
 * ring buffer and bt_poll() pushes bytes out from the main loop, so it never
 * gets stuck and never blocks the sensor loop.
 *
 * PINS:
 *   I2C1   : PB6 (SCL), PB7 (SDA)  -> MPU6050, HMC5883L/QMC5883L, OLED (shared bus)
 *   USART1 : PA9 (TX), PA10 (RX)   -> GPS      (9600)   GPS TX  -> PA10
 *   USART2 : PA2 (TX), PA3 (RX)    -> Bluetooth (9600)  PA2 -> HC-05 RXD, PA3 <- HC-05 TXD
 *   SPI2   : PB13 SCK, PB14 MISO, PB15 MOSI, PB12 CS -> SD card
 *
 * Needs in stm32f4xx_hal_conf.h: GPIO, RCC, CORTEX, I2C, UART, SPI modules enabled.
 * Needs in ffconf.h: FF_FS_READONLY 0, FF_FS_MINIMIZE 0 (f_lseek), FF_VOLUMES 1.
 */

#include "stm32f4xx_hal.h"
#include "ff.h"
#include "diskio.h"
#include "oled.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ---------------- Configuration ---------------- */
#define MPU_ADDR            (0x68 << 1)
#define HMC_ADDR            (0x1E << 1)
#define QMC_ADDR            (0x0D << 1)

#define ACC_LIMIT_G         2.0f      /* accident if |accel| exceeds this (g)           */
#define GYRO_LIMIT_DPS      200.0f    /* or if |gyro| exceeds this (deg/s)              */
#define ACCIDENT_HOLD_MS    10000     /* keep "accident" state this long after last hit */

#define SENSOR_PERIOD_MS    50
#define REPORT_PERIOD_MS    1000      /* Bluetooth + OLED update period                 */
#define GPS_TIMEOUT_MS      5000      /* no valid f
ix for this long -> use fallback     */
#define MAG_RETRY_MS        2000      /* re-detect magnetometer if none found           */

#define FALLBACK_LAT        10.9027   /* Amrita Vishwa Vidyapeetham, Coimbatore (approx) */
#define FALLBACK_LON        76.9006

#define BT_BUF_SIZE         1024      /* Bluetooth ring buffer (bytes)                  */

/* ---------------- Handles ---------------- */
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef huart1;   /* GPS */
UART_HandleTypeDef huart2;   /* Bluetooth */
SPI_HandleTypeDef  hspi2;    /* SD card */

/* ---------------- Data ---------------- */
static float ax, ay, az, gx, gy, gz;     /* g, deg/s */
static float mx, my, mz, heading;        /* gauss, deg */
static float amag, gmag;

static uint8_t mag_type = 0;             /* 0 = none, 1 = HMC5883L, 2 = QMC5883L */
static uint8_t mag_fail = 0;
static const char *mag_name[3] = { "NONE", "HMC", "QMC" };

static double   gps_lat = FALLBACK_LAT, gps_lon = FALLBACK_LON;
static uint8_t  gps_live = 0;            /* 1 = real fix, 0 = fallback */
static uint32_t last_fix_ms = 0;
static uint8_t  ever_fixed = 0;

static uint8_t  accident = 0;
static uint32_t last_abnormal_ms = 0;

static FATFS    fs;
static uint8_t  sd_ok = 0;
static volatile DSTATUS sd_stat = STA_NOINIT;

static char     i2c_found[32];           /* addresses found by the boot I2C scan */

/* GPS receive */
static uint8_t           gps_rx;
static char              gps_line[100];
static uint8_t           gps_idx;
static char              gps_ready[100];
static volatile uint8_t  gps_flag;

/* Bluetooth transmit ring buffer (polled) */
static uint8_t  bt_ring[BT_BUF_SIZE];
static uint16_t bt_head = 0, bt_tail = 0;

/* ---------------- Prototypes ---------------- */
static void GPIO_Init(void);
static void I2C1_Init(void);
static void UART_Init(void);
static void SPI2_Init(void);
static void i2c_scan(void);
static void sensors_init(void);
static void mag_detect(void);
static void mpu_read(void);
static void mag_read(void);
static void gps_parse(char *line);
static void bt_poll(void);
static void bt_flush(uint32_t ms);
static uint8_t bt_write(const char *s, int n);
static void sd_try_mount(void);
static void sd_log_accident(void);
static void send_alert(void);
static void send_report(void);
static void update_oled(void);
void Error_Handler(void);

/* =============================== MAIN =============================== */
int main(void)
{
    HAL_Init();                      /* runs on default 16 MHz HSI */
    GPIO_Init();
    I2C1_Init();
    UART_Init();
    SPI2_Init();

    HAL_Delay(100);
    oled_init();
    oled_clear();
    oled_print(0, 0, "Starting...", 2);
    oled_update();

    i2c_scan();
    sensors_init();
    sd_try_mount();

    /* Boot message on Bluetooth */
    {
        char b[96];
        int n = snprintf(b, sizeof(b), "BOOT: accident system started, i2c=%s\r\n", i2c_found);
        bt_write(b, n);
        bt_flush(200);
    }

    /* Boot status screen */
    {
        char l[32];
        oled_clear();
        oled_print(0, 0, "SYSTEM CHECK", 1);
        snprintf(l, sizeof(l), "MAG: %s", mag_name[mag_type]);
        oled_print(0, 12, l, 1);
        snprintf(l, sizeof(l), "SD : %s", sd_ok ? "OK" : "ERROR");
        oled_print(0, 24, l, 1);
        oled_print(0, 36, "BT : polled TX", 1);
        snprintf(l, sizeof(l), "I2C:%s", i2c_found);
        oled_print(0, 48, l, 1);
        oled_update();
        HAL_Delay(3000);
    }

    HAL_UART_Receive_IT(&huart1, &gps_rx, 1);   /* start GPS reception */

    uint32_t t_sensor = 0, t_report = 0, t_mag = 0;

    while (1)
    {
        uint32_t now = HAL_GetTick();

        /* ---- Push pending Bluetooth bytes ---- */
        bt_poll();

        /* ---- GPS sentence ready? ---- */
        if (gps_flag) {
            gps_parse(gps_ready);
            gps_flag = 0;
        }

        /* ---- GPS fallback logic ---- */
        if (ever_fixed && (now - last_fix_ms) < GPS_TIMEOUT_MS) {
            gps_live = 1;
        } else {
            gps_live = 0;
            gps_lat = FALLBACK_LAT;
            gps_lon = FALLBACK_LON;
        }

        /* ---- Magnetometer re-detect if missing ---- */
        if (mag_type == 0 && (now - t_mag) >= MAG_RETRY_MS) {
            t_mag = now;
            mag_detect();
        }

        /* ---- Sensors + accident detection ---- */
        if (now - t_sensor >= SENSOR_PERIOD_MS) {
            t_sensor = now;
            mpu_read();
            mag_read();

            if (amag > ACC_LIMIT_G || gmag > GYRO_LIMIT_DPS) {
                last_abnormal_ms = now;
                if (!accident) {
                    accident = 1;
                    send_alert();            /* 1st: Bluetooth alert (sent out fully) */
                    update_oled();           /* 2nd: display                          */
                    sd_log_accident();       /* 3rd: slow SD write                    */
                    t_report = HAL_GetTick();
                }
            } else if (accident && (now - last_abnormal_ms) > ACCIDENT_HOLD_MS) {
                accident = 0;
            }
        }

        /* ---- Periodic report ---- */
        if (now - t_report >= REPORT_PERIOD_MS) {
            t_report = now;
            send_report();
            update_oled();
        }
    }
}

/* =============================== SENSORS =============================== */
static HAL_StatusTypeDef i2c_wr(uint16_t addr, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

/* Lists every responding 7-bit address, e.g. "3C 68 1E" */
static void i2c_scan(void)
{
    int pos = 0;
    i2c_found[0] = 0;
    for (uint8_t a = 1; a < 128; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 5) == HAL_OK) {
            if (pos < (int)sizeof(i2c_found) - 4)
                pos += snprintf(i2c_found + pos, sizeof(i2c_found) - pos, "%02X ", a);
        }
    }
    if (pos == 0) strcpy(i2c_found, "none");
}

static void mag_detect(void)
{
    mag_type = 0;
    mag_fail = 0;

    if (HAL_I2C_IsDeviceReady(&hi2c1, HMC_ADDR, 3, 20) == HAL_OK) {
        i2c_wr(HMC_ADDR, 0x00, 0x70);   /* 8 avg, 15 Hz     */
        i2c_wr(HMC_ADDR, 0x01, 0x20);   /* gain 1.3 Ga      */
        i2c_wr(HMC_ADDR, 0x02, 0x00);   /* continuous mode  */
        mag_type = 1;
    }
    else if (HAL_I2C_IsDeviceReady(&hi2c1, QMC_ADDR, 3, 20) == HAL_OK) {
        i2c_wr(QMC_ADDR, 0x0A, 0x80);   /* soft reset */
        HAL_Delay(5);
        i2c_wr(QMC_ADDR, 0x0B, 0x01);   /* set/reset period        */
        i2c_wr(QMC_ADDR, 0x09, 0x1D);   /* 8G, 200 Hz, continuous  */
        mag_type = 2;
    }
}

static void sensors_init(void)
{
    /* MPU6050 */
    i2c_wr(MPU_ADDR, 0x6B, 0x01);   /* wake up, clock = gyro X PLL     */
    HAL_Delay(10);
    i2c_wr(MPU_ADDR, 0x19, 0x07);   /* sample rate divider             */
    i2c_wr(MPU_ADDR, 0x1A, 0x03);   /* DLPF ~44 Hz                     */
    i2c_wr(MPU_ADDR, 0x1B, 0x08);   /* gyro  +-500 dps  (65.5 LSB/dps) */
    i2c_wr(MPU_ADDR, 0x1C, 0x10);   /* accel +-8 g      (4096 LSB/g)   */
    i2c_wr(MPU_ADDR, 0x6A, 0x00);   /* I2C master off                  */
    i2c_wr(MPU_ADDR, 0x37, 0x02);   /* I2C bypass (HMC/QMC behind MPU on GY-87) */
    HAL_Delay(10);

    /* Magnetometer: auto-detect HMC5883L or QMC5883L */
    mag_detect();
}

static void mpu_read(void)
{
    uint8_t b[14];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, 0x3B, I2C_MEMADD_SIZE_8BIT, b, 14, 100) != HAL_OK)
        return;

    int16_t rax = (int16_t)((b[0] << 8) | b[1]);
    int16_t ray = (int16_t)((b[2] << 8) | b[3]);
    int16_t raz = (int16_t)((b[4] << 8) | b[5]);
    int16_t rgx = (int16_t)((b[8] << 8) | b[9]);
    int16_t rgy = (int16_t)((b[10] << 8) | b[11]);
    int16_t rgz = (int16_t)((b[12] << 8) | b[13]);

    ax = rax / 4096.0f;  ay = ray / 4096.0f;  az = raz / 4096.0f;
    gx = rgx / 65.5f;    gy = rgy / 65.5f;    gz = rgz / 65.5f;

    amag = sqrtf(ax * ax + ay * ay + az * az);
    gmag = sqrtf(gx * gx + gy * gy + gz * gz);
}

static void mag_read(void)
{
    uint8_t b[6];

    if (mag_type == 1) {                           /* HMC5883L: big-endian, X Z Y */
        if (HAL_I2C_Mem_Read(&hi2c1, HMC_ADDR, 0x03, I2C_MEMADD_SIZE_8BIT, b, 6, 100) != HAL_OK) {
            if (++mag_fail >= 5) mag_type = 0;     /* lost -> re-detect later */
            return;
        }
        mx = (int16_t)((b[0] << 8) | b[1]) / 1090.0f;
        mz = (int16_t)((b[2] << 8) | b[3]) / 1090.0f;
        my = (int16_t)((b[4] << 8) | b[5]) / 1090.0f;
    }
    else if (mag_type == 2) {                      /* QMC5883L: little-endian, X Y Z */
        if (HAL_I2C_Mem_Read(&hi2c1, QMC_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, b, 6, 100) != HAL_OK) {
            if (++mag_fail >= 5) mag_type = 0;
            return;
        }
        mx = (int16_t)((b[1] << 8) | b[0]) / 3000.0f;
        my = (int16_t)((b[3] << 8) | b[2]) / 3000.0f;
        mz = (int16_t)((b[5] << 8) | b[4]) / 3000.0f;
    }
    else {
        return;
    }

    mag_fail = 0;
    heading = atan2f(my, mx) * 57.29578f;
    if (heading < 0) heading += 360.0f;
}

/* =============================== GPS =============================== */
static double nmea_to_deg(const char *s, char hemi)
{
    if (*s == 0) return 0.0;
    double v   = atof(s);
    int    d   = (int)(v / 100.0);
    double deg = d + (v - d * 100.0) / 60.0;
    if (hemi == 'S' || hemi == 'W') deg = -deg;
    return deg;
}

/* parses $xxRMC sentences: time,status,lat,N/S,lon,E/W,... */
static void gps_parse(char *line)
{
    if (strlen(line) < 7 || strncmp(line + 3, "RMC", 3) != 0) return;

    char *f[13];
    int   n = 0;
    char *p = line;
    f[n++] = p;
    while (*p && n < 13) {
        if (*p == ',') { *p = 0; f[n++] = p + 1; }
        p++;
    }
    if (n < 7) return;

    if (f[2][0] == 'A' && f[3][0] != 0 && f[5][0] != 0) {     /* A = valid fix */
        gps_lat = nmea_to_deg(f[3], f[4][0]);
        gps_lon = nmea_to_deg(f[5], f[6][0]);
        last_fix_ms = HAL_GetTick();
        ever_fixed = 1;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h == &huart1) {
        char c = (char)gps_rx;
        if (c == '$') gps_idx = 0;
        if (gps_idx < sizeof(gps_line) - 1) gps_line[gps_idx++] = c;
        if (c == '\n') {
            gps_line[gps_idx] = 0;
            if (!gps_flag) {
                memcpy(gps_ready, gps_line, gps_idx + 1);
                gps_flag = 1;
            }
            gps_idx = 0;
        }
        HAL_UART_Receive_IT(&huart1, &gps_rx, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h == &huart1) {                         /* overrun/noise: restart reception */
        __HAL_UART_CLEAR_OREFLAG(h);
        HAL_UART_Receive_IT(&huart1, &gps_rx, 1);
    }
}

/* =============================== BLUETOOTH =============================== */
static uint16_t bt_free(void)
{
    return (uint16_t)((bt_tail + BT_BUF_SIZE - bt_head - 1) % BT_BUF_SIZE);
}

/* Queues a whole message; drops it (returns 0) if it does not fit,
 * so the phone never receives half a line. */
static uint8_t bt_write(const char *s, int n)
{
    if (n <= 0 || n > (int)bt_free()) return 0;
    while (n--) {
        bt_ring[bt_head] = (uint8_t)*s++;
        bt_head = (uint16_t)((bt_head + 1) % BT_BUF_SIZE);
    }
    return 1;
}

/* Moves bytes into the USART2 data register while it has room. Never waits. */
static void bt_poll(void)
{
    while (bt_tail != bt_head && (USART2->SR & USART_SR_TXE)) {
        USART2->DR = bt_ring[bt_tail];
        bt_tail = (uint16_t)((bt_tail + 1) % BT_BUF_SIZE);
    }
}

/* Sends everything queued, waiting at most ms. */
static void bt_flush(uint32_t ms)
{
    uint32_t t = HAL_GetTick();
    while (bt_tail != bt_head && (HAL_GetTick() - t) < ms) bt_poll();
}

/* Short, fast alert sent the moment an accident is detected */
static void send_alert(void)
{
    char buf[160];
    int n = snprintf(buf, sizeof(buf),
        "message=accident,gps=%s,lat=%.6f,lon=%.6f,acc=%.2f,gyro=%.1f\r\n",
        gps_live ? "live" : "fallback", gps_lat, gps_lon, amag, gmag);
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    bt_write(buf, n);
    bt_flush(300);              /* get the alert out before the slow SD write */
}

/* Full periodic report */
static void send_report(void)
{
    char buf[300];
    int n = snprintf(buf, sizeof(buf),
        "message=%s,gps=%s,lat=%.6f,lon=%.6f,"
        "ax=%.2f,ay=%.2f,az=%.2f,gx=%.1f,gy=%.1f,gz=%.1f,"
        "mag=%s,mx=%.2f,my=%.2f,mz=%.2f,heading=%.0f\r\n",
        accident ? "accident" : "normal",
        gps_live ? "live" : "fallback",
        gps_lat, gps_lon,
        ax, ay, az, gx, gy, gz,
        mag_name[mag_type], mx, my, mz, heading);
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    bt_write(buf, n);
}

/* =============================== OLED / SD LOG =============================== */
static void update_oled(void)
{
    char l[32];

    oled_clear();                                   /* framebuffer is OR-ed, so clear first */

    oled_print(0, 0, accident ? "ACCIDENT!" : "NORMAL", 2);   /* big status line */

    if (mag_type)
        snprintf(l, sizeof(l), "Acc:%.1fg Hdg:%03.0f", amag, heading);
    else
        snprintf(l, sizeof(l), "Acc:%.1fg Hdg:---", amag);
    oled_print(0, 20, l, 1);

    snprintf(l, sizeof(l), "LAT %.5f", gps_lat);
    oled_print(0, 32, l, 1);

    snprintf(l, sizeof(l), "LON %.5f", gps_lon);
    oled_print(0, 44, l, 1);

    snprintf(l, sizeof(l), "G:%s SD:%s M:%s",       /* max 20 chars = 120 px */
             gps_live ? "LIVE" : "FB",
             sd_ok ? "OK" : "ERR",
             mag_name[mag_type]);
    oled_print(0, 56, l, 1);

    oled_invert(accident);                          /* screen inverted during accident */
    oled_update();
}

static void sd_try_mount(void)
{
    sd_ok = (f_mount(&fs, "", 1) == FR_OK) ? 1 : 0;
}

static void sd_log_accident(void)
{
    FIL    f;
    char   buf[256];
    UINT   bw = 0;
    FRESULT r;

    if (!sd_ok) sd_try_mount();          /* card inserted late? try again */
    if (!sd_ok) return;

    r = f_open(&f, "ACCIDENT.TXT", FA_OPEN_ALWAYS | FA_WRITE);
    if (r != FR_OK) { sd_ok = 0; sd_stat = STA_NOINIT; return; }
    f_lseek(&f, f_size(&f));

    int n = snprintf(buf, sizeof(buf),
        "ACCIDENT t=%lu ms, gps=%s, lat=%.6f, lon=%.6f, "
        "acc=%.2fg (ax=%.2f ay=%.2f az=%.2f), "
        "gyro=%.1fdps (gx=%.1f gy=%.1f gz=%.1f), heading=%.0f\r\n",
        (unsigned long)HAL_GetTick(),
        gps_live ? "live" : "fallback",
        gps_lat, gps_lon,
        amag, ax, ay, az,
        gmag, gx, gy, gz, heading);
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;

    r = f_write(&f, buf, (UINT)n, &bw);
    if (r != FR_OK || bw != (UINT)n) { sd_ok = 0; sd_stat = STA_NOINIT; }
    f_sync(&f);
    f_close(&f);
}

/* Fixed timestamp for FatFs (no RTC): 2026-10-21 00:00:00 */
DWORD get_fattime(void)
{
    return ((DWORD)(2026 - 1980) << 25) | ((DWORD)10 << 21) | ((DWORD)21 << 16);
}

/* =============================== SD CARD SPI DRIVER (FatFs diskio) =============================== */
#define SD_CS_LOW()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define SD_CS_HIGH()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

#define SD_CMD0    (0)
#define SD_CMD1    (1)
#define SD_CMD8    (8)
#define SD_CMD9    (9)
#define SD_CMD12   (12)
#define SD_CMD16   (16)
#define SD_CMD17   (17)
#define SD_CMD18   (18)
#define SD_CMD24   (24)
#define SD_CMD25   (25)
#define SD_CMD55   (55)
#define SD_CMD58   (58)
#define SD_ACMD23  (0x80 + 23)
#define SD_ACMD41  (0x80 + 41)

#define SD_CT_MMC    0x01
#define SD_CT_SD1    0x02
#define SD_CT_SD2    0x04
#define SD_CT_BLOCK  0x08

static uint8_t sd_ct = 0;
static uint8_t sd_ff[512];      /* all 0xFF: dummy MOSI data while reading */
static uint8_t sd_dummy[512];   /* dummy MISO sink while writing           */

static uint8_t sd_xchg(uint8_t b)
{
    uint8_t r = 0xFF;
    HAL_SPI_TransmitReceive(&hspi2, &b, &r, 1, 50);
    return r;
}

static void sd_set_speed(uint32_t presc)
{
    __HAL_SPI_DISABLE(&hspi2);
    MODIFY_REG(hspi2.Instance->CR1, SPI_CR1_BR, presc);
    __HAL_SPI_ENABLE(&hspi2);
}

static uint8_t sd_wait_ready(uint32_t ms)
{
    uint32_t t = HAL_GetTick();
    do {
        if (sd_xchg(0xFF) == 0xFF) return 1;
    } while ((HAL_GetTick() - t) < ms);
    return 0;
}

static void sd_deselect(void)
{
    SD_CS_HIGH();
    sd_xchg(0xFF);
}

static uint8_t sd_select(void)
{
    SD_CS_LOW();
    sd_xchg(0xFF);
    if (sd_wait_ready(500)) return 1;
    sd_deselect();
    return 0;
}

static uint8_t sd_rx_block(uint8_t *buf, uint16_t len)
{
    uint8_t  tok;
    uint32_t t = HAL_GetTick();

    do {
        tok = sd_xchg(0xFF);
    } while (tok == 0xFF && (HAL_GetTick() - t) < 200);
    if (tok != 0xFE) return 0;

    if (HAL_SPI_TransmitReceive(&hspi2, sd_ff, buf, len, 200) != HAL_OK) return 0;
    sd_xchg(0xFF);              /* discard CRC */
    sd_xchg(0xFF);
    return 1;
}

static uint8_t sd_tx_block(const uint8_t *buf, uint8_t token)
{
    if (!sd_wait_ready(500)) return 0;
    sd_xchg(token);
    if (token != 0xFD) {        /* 0xFD = stop-tran token, no data */
        if (HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)buf, sd_dummy, 512, 200) != HAL_OK) return 0;
        sd_xchg(0xFF);          /* dummy CRC */
        sd_xchg(0xFF);
        if ((sd_xchg(0xFF) & 0x1F) != 0x05) return 0;   /* data accepted? */
    }
    return 1;
}

static uint8_t sd_cmd(uint8_t cmd, uint32_t arg)
{
    uint8_t n, res;

    if (cmd & 0x80) {           /* ACMD = CMD55 + CMD */
        cmd &= 0x7F;
        res = sd_cmd(SD_CMD55, 0);
        if (res > 1) return res;
    }

    if (cmd != SD_CMD12) {
        sd_deselect();
        if (!sd_select()) return 0xFF;
    }

    sd_xchg((uint8_t)(0x40 | cmd));
    sd_xchg((uint8_t)(arg >> 24));
    sd_xchg((uint8_t)(arg >> 16));
    sd_xchg((uint8_t)(arg >> 8));
    sd_xchg((uint8_t)arg);
    n = 0x01;
    if (cmd == SD_CMD0) n = 0x95;
    if (cmd == SD_CMD8) n = 0x87;
    sd_xchg(n);

    if (cmd == SD_CMD12) sd_xchg(0xFF);   /* skip stuff byte */

    n = 10;
    do {
        res = sd_xchg(0xFF);
    } while ((res & 0x80) && --n);

    return res;
}

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv) return STA_NOINIT;
    return sd_stat;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    uint8_t  n, cmd, ty = 0, ocr[4];
    uint32_t t;

    if (pdrv) return STA_NOINIT;

    memset(sd_ff, 0xFF, sizeof(sd_ff));
    sd_set_speed(SPI_BAUDRATEPRESCALER_64);          /* ~250 kHz for init */
    SD_CS_HIGH();
    for (n = 10; n; n--) sd_xchg(0xFF);              /* 80 clocks with CS high */

    for (n = 0; n < 5; n++) {                        /* enter SPI idle state */
        if (sd_cmd(SD_CMD0, 0) == 1) break;
    }

    if (n < 5) {
        t = HAL_GetTick();
        if (sd_cmd(SD_CMD8, 0x1AA) == 1) {           /* SD v2 */
            for (n = 0; n < 4; n++) ocr[n] = sd_xchg(0xFF);
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {
                while ((HAL_GetTick() - t) < 1000 && sd_cmd(SD_ACMD41, 1UL << 30)) { }
                if ((HAL_GetTick() - t) < 1000 && sd_cmd(SD_CMD58, 0) == 0) {
                    for (n = 0; n < 4; n++) ocr[n] = sd_xchg(0xFF);
                    ty = (ocr[0] & 0x40) ? (SD_CT_SD2 | SD_CT_BLOCK) : SD_CT_SD2;
                }
            }
        } else {                                     /* SD v1 or MMC */
            if (sd_cmd(SD_ACMD41, 0) <= 1) { ty = SD_CT_SD1; cmd = SD_ACMD41; }
            else                           { ty = SD_CT_MMC; cmd = SD_CMD1;   }
            while ((HAL_GetTick() - t) < 1000 && sd_cmd(cmd, 0)) { }
            if ((HAL_GetTick() - t) >= 1000 || sd_cmd(SD_CMD16, 512) != 0) ty = 0;
        }
    }

    sd_ct = ty;
    sd_deselect();

    if (ty) {
        sd_stat &= (DSTATUS)~STA_NOINIT;
        sd_set_speed(SPI_BAUDRATEPRESCALER_8);       /* ~2 MHz normal operation */
    } else {
        sd_stat = STA_NOINIT;
    }
    return sd_stat;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv || !count) return RES_PARERR;
    if (sd_stat & STA_NOINIT) return RES_NOTRDY;

    if (!(sd_ct & SD_CT_BLOCK)) sector *= 512;

    if (count == 1) {
        if (sd_cmd(SD_CMD17, sector) == 0 && sd_rx_block(buff, 512)) count = 0;
    } else {
        if (sd_cmd(SD_CMD18, sector) == 0) {
            do {
                if (!sd_rx_block(buff, 512)) break;
                buff += 512;
            } while (--count);
            sd_cmd(SD_CMD12, 0);
        }
    }
    sd_deselect();
    return count ? RES_ERROR : RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, DWORD sector, UINT count)
{
    if (pdrv || !count) return RES_PARERR;
    if (sd_stat & STA_NOINIT) return RES_NOTRDY;
    if (sd_stat & STA_PROTECT) return RES_WRPRT;

    if (!(sd_ct & SD_CT_BLOCK)) sector *= 512;

    if (count == 1) {
        if (sd_cmd(SD_CMD24, sector) == 0 && sd_tx_block(buff, 0xFE)) count = 0;
    } else {
        if (sd_ct & (SD_CT_SD1 | SD_CT_SD2)) sd_cmd(SD_ACMD23, count);
        if (sd_cmd(SD_CMD25, sector) == 0) {
            do {
                if (!sd_tx_block(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if (!sd_tx_block(0, 0xFD)) count = 1;
        }
    }
    sd_deselect();
    return count ? RES_ERROR : RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    DRESULT  res = RES_ERROR;
    uint8_t  csd[16], n;
    uint32_t cs;

    if (pdrv) return RES_PARERR;
    if (sd_stat & STA_NOINIT) return RES_NOTRDY;

    switch (cmd) {
    case CTRL_SYNC:
        if (sd_select()) res = RES_OK;
        break;

    case GET_SECTOR_COUNT:
        if (sd_cmd(SD_CMD9, 0) == 0 && sd_rx_block(csd, 16)) {
            if ((csd[0] >> 6) == 1) {                       /* SDC v2 */
                cs = csd[9] + ((uint32_t)csd[8] << 8) + ((uint32_t)(csd[7] & 63) << 16) + 1;
                *(DWORD *)buff = cs << 10;
            } else {                                        /* SDC v1 / MMC */
                n  = (uint8_t)((csd[5] & 15) + ((csd[10] & 128) >> 7) + ((csd[9] & 3) << 1) + 2);
                cs = (csd[8] >> 6) + ((uint32_t)csd[7] << 2) + ((uint32_t)(csd[6] & 3) << 10) + 1;
                *(DWORD *)buff = cs << (n - 9);
            }
            res = RES_OK;
        }
        break;

    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 128;
        res = RES_OK;
        break;

    default:
        res = RES_PARERR;
        break;
    }

    sd_deselect();
    return res;
}

/* =============================== PERIPHERAL INIT =============================== */
static void GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* SD card chip select on PB12, idle high */
    GPIO_InitTypeDef g = {0};
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    g.Pin   = GPIO_PIN_12;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
}

static void I2C1_Init(void)
{
    memset(&hi2c1, 0, sizeof(hi2c1));
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 400000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void UART_Init(void)
{
    /* Each handle is cleared and set up independently, so HAL state is RESET
     * and HAL_UART_MspInit() is guaranteed to run (clock + pins). */
    memset(&huart1, 0, sizeof(huart1));
    huart1.Instance          = USART1;           /* GPS: 9600 */
    huart1.Init.BaudRate     = 9600;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();

    memset(&huart2, 0, sizeof(huart2));
    huart2.Instance          = USART2;           /* Bluetooth: 9600 (HC-05 default) */
    huart2.Init.BaudRate     = 9600;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();

    /* GPS reception is interrupt driven; Bluetooth TX is polled (no IRQ). */
    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static void SPI2_Init(void)
{
    memset(&hspi2, 0, sizeof(hspi2));
    hspi2.Instance               = SPI2;
    hspi2.Init.Mode              = SPI_MODE_MASTER;
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2.Init.NSS               = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;  /* ~250 kHz for SD init; raised after init */
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 10;
    if (HAL_SPI_Init(&hspi2) != HAL_OK) Error_Handler();
}

/* ---------------- MSP (pin / clock setup used by HAL_xxx_Init) ---------------- */
void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
    if (h->Instance == I2C1) {
        GPIO_InitTypeDef g = {0};
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_I2C1_CLK_ENABLE();
        g.Pin       = GPIO_PIN_6 | GPIO_PIN_7;     /* PB6 SCL, PB7 SDA */
        g.Mode      = GPIO_MODE_AF_OD;
        g.Pull      = GPIO_PULLUP;
        g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        g.Alternate = GPIO_AF4_I2C1;
        HAL_GPIO_Init(GPIOB, &g);
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *h)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    if (h->Instance == USART1) {                   /* PA9 TX, PA10 RX */
        __HAL_RCC_USART1_CLK_ENABLE();
        g.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
        g.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &g);
    }
    else if (h->Instance == USART2) {              /* PA2 TX, PA3 RX */
        __HAL_RCC_USART2_CLK_ENABLE();
        g.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
        g.Alternate = GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOA, &g);
    }
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *h)
{
    if (h->Instance == SPI2) {
        GPIO_InitTypeDef g = {0};
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_SPI2_CLK_ENABLE();

        g.Pin       = GPIO_PIN_13 | GPIO_PIN_15;   /* SCK, MOSI */
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_NOPULL;
        g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        g.Alternate = GPIO_AF5_SPI2;
        HAL_GPIO_Init(GPIOB, &g);

        g.Pin  = GPIO_PIN_14;                      /* MISO, pull-up keeps it stable when idle */
        g.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(GPIOB, &g);
    }
}

/* ---------------- Interrupt handlers (delete duplicates from stm32f4xx_it.c) ---------------- */
void SysTick_Handler(void)   { HAL_IncTick(); }
void USART1_IRQHandler(void) { HAL_UART_IRQHandler(&huart1); }

void Error_Handler(void)
{
    while (1) { }
}
