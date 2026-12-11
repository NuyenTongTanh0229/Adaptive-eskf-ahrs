/**
 * @file    bmi270_port.c
 * @brief   STM32H7A3 HAL port layer for the Bosch BMI270 SensorAPI.
 *
 * Hardware:
 *   - SPI1  (CPOL=0, CPHA=0, 8-bit, MSB-first, max 10 MHz)
 *   - CS    → PA4  (active-low, driven by GPIO)
 *
 * Drop this file (plus bmi270_port.h) alongside the Bosch SensorAPI
 * sources and add them all to your CMakeLists / Makefile.
 */

#include "bmi270_port.h"
#include "bmi270.h"
#include <string.h>
#include <stdio.h>

/* Set to 1 to trace every SPI transaction over the debug UART/USB while
 * chasing a stuck/hanging transfer. Leave at 0 for normal operation --
 * at the read rate this driver is called from main_app.c this would
 * otherwise flood the link. */
#ifndef BMI270_PORT_TRACE
#define BMI270_PORT_TRACE 0
#endif

/* ── Internal state ──────────────────────────────────────────── */
static struct bmi2_dev  s_dev;
static uint8_t          s_dev_addr = BMI2_SPI_INTF; /* used as intf_ptr tag */

/* ── Range state (track current configuration) ──────────────── */
uint8_t BMI270_CurrentAccelRange = BMI270_ACCEL_RANGE;
uint8_t BMI270_CurrentGyroRange = BMI270_GYRO_RANGE;

/* ── CS helpers ──────────────────────────────────────────────── */
static inline void cs_low(void)
{
    HAL_GPIO_WritePin(BMI270_CS_PORT, BMI270_CS_PIN, GPIO_PIN_RESET);
}

static inline void cs_high(void)
{
    HAL_GPIO_WritePin(BMI270_CS_PORT, BMI270_CS_PIN, GPIO_PIN_SET);
}

/*
 * If a previous transaction left the SPI peripheral in anything other than
 * "ready" (e.g. it errored out mid-transfer, or the bus glitched), the next
 * HAL_SPI_TransmitReceive() call would just return HAL_BUSY immediately --
 * but any code that doesn't check that return value would then silently
 * keep "succeeding" with stale data forever. Force it back to a known
 * state before every transaction so a single bad transfer can't wedge
 * the peripheral for good.
 */
static void spi_recover_if_stuck(void)
{
    if (HAL_SPI_GetState(&BMI270_SPI_HANDLE) != HAL_SPI_STATE_READY) {
        HAL_SPI_Abort(&BMI270_SPI_HANDLE);
        cs_high();
    }
}

/* ── Bosch SensorAPI callbacks ───────────────────────────────── */

/**
 * SPI read:
 *   The BMI270 SPI protocol:  [reg | 0x80] then N dummy bytes → N data bytes
 *   The SensorAPI already ORs the read bit before calling us, BUT the H7 HAL
 *   TransmitReceive is full-duplex, so we send reg_addr in byte-0 and read
 *   the sensor's response from byte-1 onward (first byte is a dummy).
 */
BMI2_INTF_RETURN_TYPE bmi270_spi_read(uint8_t  reg_addr,
                                       uint8_t *reg_data,
                                       uint32_t length,
                                       void    *intf_ptr)
{
    (void)intf_ptr;

    /*
     * Allocate a local TX buffer: [reg | 0x80, 0x00 × length]
     * and RX buffer:              [dummy,       data × length]
     * Total transfer = 1 (addr) + length bytes.
     */
    uint8_t tx[length + 1u];
    uint8_t rx[length + 1u];

    memset(tx, 0x00, sizeof(tx));
    tx[0] = reg_addr | 0x80u;   /* set read bit */

#if BMI270_PORT_TRACE
    printf("[bmi270 spi] read  reg=0x%02X len=%lu >>>\r\n", reg_addr, (unsigned long)length);
#endif

    spi_recover_if_stuck();

    cs_low();
    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(&BMI270_SPI_HANDLE, tx, rx,
                                (uint16_t)(length + 1u),
                                BMI270_SPI_TIMEOUT_MS);
    cs_high();

#if BMI270_PORT_TRACE
    printf("[bmi270 spi] read  reg=0x%02X status=%d <<<\r\n", reg_addr, (int)status);
#endif

    if (status != HAL_OK) {
        HAL_SPI_Abort(&BMI270_SPI_HANDLE);
        return BMI2_E_COM_FAIL;
    }

    /* Copy data bytes (skip the dummy first byte) */
    memcpy(reg_data, &rx[1], length);
    return BMI2_OK;
}

BMI2_INTF_RETURN_TYPE bmi270_spi_write(uint8_t        reg_addr,
                                        const uint8_t *reg_data,
                                        uint32_t       length,
                                        void          *intf_ptr)
{
    (void)intf_ptr;

    /* Pack [addr, data...] into a contiguous buffer */
    uint8_t tx[length + 1u];
    tx[0] = reg_addr & 0x7Fu;   /* clear read bit (should already be clear) */
    memcpy(&tx[1], reg_data, length);

#if BMI270_PORT_TRACE
    printf("[bmi270 spi] write reg=0x%02X len=%lu >>>\r\n", reg_addr, (unsigned long)length);
#endif

    spi_recover_if_stuck();

    cs_low();
    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(&BMI270_SPI_HANDLE, tx,
                         (uint16_t)(length + 1u),
                         BMI270_SPI_TIMEOUT_MS);
    cs_high();

#if BMI270_PORT_TRACE
    printf("[bmi270 spi] write reg=0x%02X status=%d <<<\r\n", reg_addr, (int)status);
#endif

    if (status != HAL_OK) {
        HAL_SPI_Abort(&BMI270_SPI_HANDLE);
        return BMI2_E_COM_FAIL;
    }

    return BMI2_OK;
}

/**
 * Microsecond delay via the Cortex-M7 DWT cycle counter.
 *
 * bmi2_get_regs() calls dev->delay_us() after *every* register read
 * (2 us normally, 450 us in advanced power-save mode) -- including the
 * per-sample accel/gyro reads in the hot path. Rounding every such call
 * up to HAL_Delay(1 ms) (as a naive tick-based implementation would)
 * silently adds ~1-2 ms to every single BMI270_ReadAccelGyro() call,
 * which is what capped the sample rate at ~337 Hz instead of 1 kHz.
 */
static uint8_t s_dwt_started = 0;

static void dwt_init(void)
{
    if (s_dwt_started) return;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_dwt_started = 1;
}

void bmi270_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;

    if (period == 0u) return;

    /* For long init-time delays (>= 1 ms), a tick-based HAL_Delay is both
     * accurate enough and lets other bounded loops rely on HAL_GetTick()
     * ticking normally; only the short in-loop delays need cycle accuracy. */
    if (period >= 1000u) {
        HAL_Delay((period + 999u) / 1000u);
        return;
    }

    dwt_init();
    uint32_t cycles = period * (SystemCoreClock / 1000000UL);
    uint32_t start  = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles) {
        /* busy-wait */
    }
}

/* ── Public API ──────────────────────────────────────────────── */

int8_t BMI270_Init(void)
{
    int8_t rslt;

    /* CS idle-high */
    cs_high();

    /* Wire up the Bosch SensorAPI device descriptor */
    s_dev.intf      = BMI2_SPI_INTF;
    s_dev.intf_ptr  = &s_dev_addr;
    s_dev.read      = bmi270_spi_read;
    s_dev.write     = bmi270_spi_write;
    s_dev.delay_us  = bmi270_delay_us;

    /* Required: SPI needs a dummy read after power-up */
    s_dev.read_write_len = 32u;  /* max burst length */

    /* Soft-reset + load config file (≈ 200 ms) */
    rslt = bmi270_init(&s_dev);
    if (rslt != BMI2_OK) return rslt;

    /* The sensor boots into advanced power-save mode, which makes every
     * single register read (bmi2_get_regs) wait out a 450 us wake-up
     * delay -- fine for occasional polling, but it caps continuous
     * accel/gyro sampling well below 1 kHz. Disable it for continuous
     * high-rate reads; per-read delay drops to 2 us. */
    rslt = bmi2_set_adv_power_save(BMI2_DISABLE, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    /* ── Accel config ─────────────────────────────────────────── */
    struct bmi2_sens_config cfg[2];

    cfg[0].type = BMI2_ACCEL;
    rslt = bmi2_get_sensor_config(cfg, 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    cfg[0].cfg.acc.odr    = BMI270_ACCEL_ODR;
    cfg[0].cfg.acc.range  = BMI270_CurrentAccelRange;
    cfg[0].cfg.acc.bwp    = BMI2_ACC_OSR4_AVG1;  /* low-latency */
    cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

    /* ── Gyro config ──────────────────────────────────────────── */
    cfg[1].type = BMI2_GYRO;
    rslt = bmi2_get_sensor_config(&cfg[1], 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    cfg[1].cfg.gyr.odr        = BMI270_GYRO_ODR;
    cfg[1].cfg.gyr.range      = BMI270_CurrentGyroRange;
    cfg[1].cfg.gyr.bwp        = BMI2_GYR_NORMAL_MODE;
    cfg[1].cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
    cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

    rslt = bmi2_set_sensor_config(cfg, 2, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    /* Enable both sensors */
    uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_GYRO };
    rslt = bmi2_sensor_enable(sens_list, 2, &s_dev);

    return rslt;
}

int8_t BMI270_ReadData(BMI270_Data_t *out)
{
    if (out == NULL) return BMI2_E_NULL_PTR;

    struct bmi2_sens_data data = { { 0 } };
    int8_t rslt = bmi2_get_sensor_data(&data, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    /*
     * Convert raw LSB → physical units using dynamic sensitivity based on
     * current range settings.
     *
     * Accel sensitivity (lsb/g):
     *   ±2g  → 16384,  ±4g  → 8192,  ±8g  → 4096,  ±16g → 2048
     *
     * Gyro sensitivity (lsb/°s):
     *   ±125  → 262.4,  ±250  → 131.2,  ±500 → 65.6
     *   ±1000 → 32.8,   ±2000 → 16.4
     */
    
    /* Get current scaling factors based on active ranges */
    float accel_lsb_per_g, gyro_lsb_per_dps;
    
    switch (BMI270_CurrentAccelRange) {
        case BMI2_ACC_RANGE_2G:  accel_lsb_per_g = 16384.0f; break;
        case BMI2_ACC_RANGE_4G:  accel_lsb_per_g = 8192.0f;  break;
        case BMI2_ACC_RANGE_8G:  accel_lsb_per_g = 4096.0f;  break;
        case BMI2_ACC_RANGE_16G: accel_lsb_per_g = 2048.0f;  break;
        default: accel_lsb_per_g = 2048.0f;  /* fallback */
    }
    
    switch (BMI270_CurrentGyroRange) {
        case BMI2_GYR_RANGE_125:  gyro_lsb_per_dps = 262.4f;  break;
        case BMI2_GYR_RANGE_250:  gyro_lsb_per_dps = 131.2f;  break;
        case BMI2_GYR_RANGE_500:  gyro_lsb_per_dps = 65.6f;   break;
        case BMI2_GYR_RANGE_1000: gyro_lsb_per_dps = 32.8f;   break;
        case BMI2_GYR_RANGE_2000: gyro_lsb_per_dps = 16.4f;   break;
        default: gyro_lsb_per_dps = 16.4f;  /* fallback */
    }

    out->accel_x_g   = (float)data.acc.x / accel_lsb_per_g;
    out->accel_y_g   = (float)data.acc.y / accel_lsb_per_g;
    out->accel_z_g   = (float)data.acc.z / accel_lsb_per_g;

    out->gyro_x_dps  = (float)data.gyr.x / gyro_lsb_per_dps;
    out->gyro_y_dps  = (float)data.gyr.y / gyro_lsb_per_dps;
    out->gyro_z_dps  = (float)data.gyr.z / gyro_lsb_per_dps;

    return BMI2_OK;
}

int8_t BMI270_ReadAccelGyro(int16_t *accel, int16_t *gyro)
{
    struct bmi2_sens_data data = { { 0 } };
    int8_t rslt = bmi2_get_sensor_data(&data, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    accel[0] = data.acc.x;
    accel[1] = data.acc.y;
    accel[2] = data.acc.z;

    gyro[0] = data.gyr.x;
    gyro[1] = data.gyr.y;
    gyro[2] = data.gyr.z;

    return BMI2_OK;
}

int8_t BMI270_SetAccelRange(uint8_t range)
{
    int8_t rslt;
    struct bmi2_sens_config cfg;

    /* Validate range parameter */
    if (range > BMI2_ACC_RANGE_16G) {
        return BMI2_E_INVALID_INPUT;
    }

    cfg.type = BMI2_ACCEL;
    rslt = bmi2_get_sensor_config(&cfg, 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    cfg.cfg.acc.range = range;

    rslt = bmi2_set_sensor_config(&cfg, 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    /* Hardware register read-back verification (Register 0x41: ACC_RANGE) */
    uint8_t reg_val = 0;
    rslt = bmi2_get_regs(BMI2_ACC_CONF_ADDR + 1, &reg_val, 1, &s_dev);
    if (rslt != BMI2_OK || (reg_val & 0x03) != range) {
        return BMI2_E_COM_FAIL; /* Verification failed */
    }

    /* Update global state */
    BMI270_CurrentAccelRange = range;

    return BMI2_OK;
}

int8_t BMI270_SetGyroRange(uint8_t range)
{
    int8_t rslt;
    struct bmi2_sens_config cfg;

    /* Validate range parameter */
    if (range > BMI2_GYR_RANGE_125) {
        return BMI2_E_INVALID_INPUT;
    }

    cfg.type = BMI2_GYRO;
    rslt = bmi2_get_sensor_config(&cfg, 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    cfg.cfg.gyr.range = range;

    rslt = bmi2_set_sensor_config(&cfg, 1, &s_dev);
    if (rslt != BMI2_OK) return rslt;

    /* Hardware register read-back verification (Register 0x43: GYR_RANGE) */
    uint8_t reg_val = 0;
    rslt = bmi2_get_regs(BMI2_GYR_CONF_ADDR + 1, &reg_val, 1, &s_dev);
    if (rslt != BMI2_OK || (reg_val & 0x07) != range) {
        return BMI2_E_COM_FAIL; /* Verification failed */
    }

    /* Update global state */
    BMI270_CurrentGyroRange = range;

    return BMI2_OK;
}