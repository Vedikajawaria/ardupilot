/**
 * @file AP_InertialSensor_BMI088.cpp
 * @brief Full C++ driver for Bosch BMI088 6-axis IMU
 *        Compatible with ArduPilot AP_InertialSensor backend
 *        and Betaflight SPI HAL patterns.
 *
 * Hardware:   Bosch BMI088 (separate accel + gyro die, dual CS lines)
 * Interface:  SPI Mode 0 (CPOL=0, CPHA=0), up to 10 MHz
 * Author:     Your Name
 * License:    GPLv3
 *
 * Datasheet ref: BST-BMI088-DS001-12 (Bosch Sensortec)
 *
 * ─── CRITICAL SPI QUIRK ───────────────────────────────────────────────────
 *  Accelerometer reads require ONE dummy byte discarded after the address.
 *  Gyroscope reads do NOT require this. See §6.1.2 of the datasheet.
 * ─────────────────────────────────────────────────────────────────────────
 */

#include "AP_InertialSensor_BMI088.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_Math/AP_Math.h>
#include <stdio.h>

extern const AP_HAL::HAL &hal;

// ═══════════════════════════════════════════════════════════════════════════
//  REGISTER MAP — ACCELEROMETER
//  All addresses per datasheet Table 4 (§4.7)
// ═══════════════════════════════════════════════════════════════════════════
namespace BMI088Reg {
    namespace Accel {
        static constexpr uint8_t CHIP_ID        = 0x00; ///< Expected: 0x1E
        static constexpr uint8_t ERR_REG        = 0x02; ///< Error flags
        static constexpr uint8_t STATUS         = 0x03; ///< Data-ready bit
        static constexpr uint8_t DATA_X_LSB     = 0x12; ///< Burst read start
        static constexpr uint8_t DATA_X_MSB     = 0x13;
        static constexpr uint8_t DATA_Y_LSB     = 0x14;
        static constexpr uint8_t DATA_Y_MSB     = 0x15;
        static constexpr uint8_t DATA_Z_LSB     = 0x16;
        static constexpr uint8_t DATA_Z_MSB     = 0x17;
        static constexpr uint8_t SENSOR_TIME_0  = 0x18; ///< 24-bit sensor time
        static constexpr uint8_t SENSOR_TIME_1  = 0x19;
        static constexpr uint8_t SENSOR_TIME_2  = 0x1A;
        static constexpr uint8_t TEMP_MSB       = 0x22; ///< Temperature (11-bit)
        static constexpr uint8_t TEMP_LSB       = 0x23;
        static constexpr uint8_t CONF           = 0x40; ///< ODR + bandwidth
        static constexpr uint8_t RANGE          = 0x41; ///< Full-scale range
        static constexpr uint8_t INT1_IO_CONF   = 0x53; ///< INT1 pin config
        static constexpr uint8_t INT2_IO_CONF   = 0x54; ///< INT2 pin config
        static constexpr uint8_t INT1_INT2_MAP  = 0x58; ///< Interrupt mapping
        static constexpr uint8_t PWR_CONF       = 0x7C; ///< Power config
        static constexpr uint8_t PWR_CTRL       = 0x7D; ///< Power control
        static constexpr uint8_t SOFTRESET      = 0x7E; ///< Write 0xB6 to reset
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  REGISTER MAP — GYROSCOPE
    //  All addresses per datasheet Table 17 (§5.7)
    // ═══════════════════════════════════════════════════════════════════════
    namespace Gyro {
        static constexpr uint8_t CHIP_ID        = 0x00; ///< Expected: 0x0F
        static constexpr uint8_t RATE_X_LSB     = 0x02; ///< Burst read start
        static constexpr uint8_t RATE_X_MSB     = 0x03;
        static constexpr uint8_t RATE_Y_LSB     = 0x04;
        static constexpr uint8_t RATE_Y_MSB     = 0x05;
        static constexpr uint8_t RATE_Z_LSB     = 0x06;
        static constexpr uint8_t RATE_Z_MSB     = 0x07;
        static constexpr uint8_t INT_STAT_1     = 0x0A; ///< Interrupt status
        static constexpr uint8_t RANGE          = 0x0F; ///< Full-scale range
        static constexpr uint8_t BANDWIDTH      = 0x10; ///< ODR + filter BW
        static constexpr uint8_t LPM1           = 0x11; ///< Power mode
        static constexpr uint8_t SOFTRESET      = 0x14; ///< Write 0xB6 to reset
        static constexpr uint8_t INT_CTRL       = 0x15; ///< Interrupt enable
        static constexpr uint8_t INT3_INT4_IO   = 0x16; ///< INT3/4 pin config
        static constexpr uint8_t INT3_INT4_MAP  = 0x18; ///< Interrupt mapping
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  CONFIGURATION VALUES
// ═══════════════════════════════════════════════════════════════════════════
namespace BMI088Cfg {
    // Identity
    static constexpr uint8_t ACC_CHIP_ID        = 0x1E;
    static constexpr uint8_t GYR_CHIP_ID        = 0x0F;

    // Soft reset command (same for both accel and gyro)
    static constexpr uint8_t SOFTRESET_CMD      = 0xB6;

    // Accelerometer: ACC_CONF register (§4.4.1)
    // [7:4] = acc_bwp (bandwidth), [3:0] = acc_odr
    // 0xAC = normal mode, ODR=1600 Hz, BW=norm  (recommended for drones)
    static constexpr uint8_t ACC_CONF_1600HZ    = 0xAC;
    // 0xA8 = normal mode, ODR=100 Hz (low-speed fallback)
    static constexpr uint8_t ACC_CONF_100HZ     = 0xA8;

    // Accelerometer range (ACC_RANGE register, §4.4.2)
    static constexpr uint8_t ACC_RANGE_3G       = 0x00; ///< ±3g
    static constexpr uint8_t ACC_RANGE_6G       = 0x01; ///< ±6g  ← default
    static constexpr uint8_t ACC_RANGE_12G      = 0x02; ///< ±12g
    static constexpr uint8_t ACC_RANGE_24G      = 0x03; ///< ±24g

    // Accelerometer power (§4.4.6 / 4.4.7)
    static constexpr uint8_t ACC_PWR_CONF_ACTIVE  = 0x00; ///< Active mode
    static constexpr uint8_t ACC_PWR_CONF_SUSPEND = 0x03; ///< Suspend
    static constexpr uint8_t ACC_PWR_CTRL_ON      = 0x04; ///< Enable accel
    static constexpr uint8_t ACC_PWR_CTRL_OFF     = 0x00; ///< Disable accel

    // Gyroscope range (GYR_RANGE register, §5.4.1)
    static constexpr uint8_t GYR_RANGE_2000DPS  = 0x00; ///< ±2000°/s ← default
    static constexpr uint8_t GYR_RANGE_1000DPS  = 0x01;
    static constexpr uint8_t GYR_RANGE_500DPS   = 0x02;
    static constexpr uint8_t GYR_RANGE_250DPS   = 0x03;
    static constexpr uint8_t GYR_RANGE_125DPS   = 0x04;

    // Gyroscope bandwidth (GYR_BANDWIDTH register, §5.4.2)
    // 0x00 = ODR 2000 Hz, Filter BW 523 Hz (best for flight controllers)
    // 0x01 = ODR 2000 Hz, Filter BW 230 Hz
    // 0x07 = ODR 100  Hz, Filter BW 32  Hz
    static constexpr uint8_t GYR_BW_2000_523   = 0x00;
    static constexpr uint8_t GYR_BW_2000_230   = 0x01;

    // Gyroscope power mode (GYR_LPM1 register, §5.4.3)
    static constexpr uint8_t GYR_PM_NORMAL      = 0x00;
    static constexpr uint8_t GYR_PM_SUSPEND     = 0x80;

    // SPI read/write bit masks
    static constexpr uint8_t SPI_READ_BIT       = 0x80; ///< Set bit7 for reads
    static constexpr uint8_t SPI_WRITE_MASK     = 0x7F; ///< Clear bit7 for writes

    // Scaling factors
    // Accel ±6g, 16-bit signed: full range = 12g over 65536 counts
    // 1 LSB = 12/65536 g = 0.0001831 g → ×9.80665 → m/s²
    static constexpr float ACC_SCALE_6G = (12.0f / 65536.0f) * GRAVITY_MSS;

    // Gyro ±2000 dps, 16-bit signed: 16.384 LSB per °/s
    // Convert to rad/s: (1/16.384) × (π/180)
    static constexpr float GYR_SCALE_2000DPS = (1.0f / 16.384f) * DEG_TO_RAD;

    // Calibration: number of samples to average for gyro zero-bias
    static constexpr uint32_t GYRO_CALIB_SAMPLES = 1000;
}

// ═══════════════════════════════════════════════════════════════════════════
//  CONSTRUCTOR
// ═══════════════════════════════════════════════════════════════════════════

AP_InertialSensor_BMI088::AP_InertialSensor_BMI088(
    AP_InertialSensor &imu,
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_accel,
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_gyro)
    : AP_InertialSensor_Backend(imu)
    , _dev_accel(std::move(dev_accel))
    , _dev_gyro(std::move(dev_gyro))
    , _accel_scale(BMI088Cfg::ACC_SCALE_6G)
    , _gyro_scale(BMI088Cfg::GYR_SCALE_2000DPS)
    , _gyro_bias{0.0f, 0.0f, 0.0f}
    , _temp_celsius(0.0f)
{
}

// ═══════════════════════════════════════════════════════════════════════════
//  STATIC FACTORY / PROBE
//  Called by AP_InertialSensor to try and detect this chip.
//  Returns nullptr if the chip is not found.
// ═══════════════════════════════════════════════════════════════════════════

AP_InertialSensor_Backend *AP_InertialSensor_BMI088::probe(
    AP_InertialSensor &imu,
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_accel,
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_gyro)
{
    if (!dev_accel || !dev_gyro) {
        return nullptr;
    }

    auto *sensor = new AP_InertialSensor_BMI088(
        imu, std::move(dev_accel), std::move(dev_gyro));

    if (!sensor || !sensor->_init_sensor()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

// ═══════════════════════════════════════════════════════════════════════════
//  LOW-LEVEL SPI HELPERS
//  The accelerometer needs a dummy byte discarded on every read.
//  The gyroscope does not.  These helpers encode that difference.
// ═══════════════════════════════════════════════════════════════════════════

/**
 * @brief Read one register from the ACCELEROMETER.
 *
 * SPI frame (3 bytes total):
 *   TX[0] = reg | 0x80   (read bit set)
 *   TX[1] = 0x00         (dummy clock)
 *   TX[2] = 0x00         (dummy clock)
 *   RX[2] = actual data  (RX[1] is the mandatory dummy byte — §6.1.2)
 */
uint8_t AP_InertialSensor_BMI088::_accel_read_reg(uint8_t reg)
{
    uint8_t tx[3] = { static_cast<uint8_t>(reg | BMI088Cfg::SPI_READ_BIT),
                      0x00, 0x00 };
    uint8_t rx[3] = {};
    _dev_accel->transfer(tx, rx, 3);
    return rx[2]; // rx[1] is dummy — discard it
}

/**
 * @brief Write one register to the ACCELEROMETER.
 *
 * SPI frame (2 bytes):
 *   TX[0] = reg & 0x7F   (write bit clear)
 *   TX[1] = value
 */
void AP_InertialSensor_BMI088::_accel_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { static_cast<uint8_t>(reg & BMI088Cfg::SPI_WRITE_MASK),
                      value };
    _dev_accel->transfer(tx, nullptr, 2);
}

/**
 * @brief Burst-read N bytes starting at reg from the ACCELEROMETER.
 *
 * Total transfer: (1 addr + 1 dummy + N data) bytes.
 * Data starts at rx[2].
 *
 * @param reg   Starting register address
 * @param buf   Output buffer (must be at least n bytes)
 * @param n     Number of data bytes to read
 */
void AP_InertialSensor_BMI088::_accel_read_burst(uint8_t reg,
                                                   uint8_t *buf,
                                                   uint8_t  n)
{
    const uint8_t frame_len = 2 + n; // addr + dummy + n data
    uint8_t tx[frame_len];
    uint8_t rx[frame_len];

    memset(tx, 0x00, frame_len);
    tx[0] = reg | BMI088Cfg::SPI_READ_BIT;

    _dev_accel->transfer(tx, rx, frame_len);

    // rx[0] = echoed addr (discard), rx[1] = dummy (discard), rx[2..] = data
    memcpy(buf, &rx[2], n);
}

/**
 * @brief Read one register from the GYROSCOPE (no dummy byte).
 *
 * SPI frame (2 bytes):
 *   TX[0] = reg | 0x80
 *   RX[1] = data
 */
uint8_t AP_InertialSensor_BMI088::_gyro_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { static_cast<uint8_t>(reg | BMI088Cfg::SPI_READ_BIT),
                      0x00 };
    uint8_t rx[2] = {};
    _dev_gyro->transfer(tx, rx, 2);
    return rx[1];
}

/**
 * @brief Write one register to the GYROSCOPE.
 */
void AP_InertialSensor_BMI088::_gyro_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = { static_cast<uint8_t>(reg & BMI088Cfg::SPI_WRITE_MASK),
                      value };
    _dev_gyro->transfer(tx, nullptr, 2);
}

/**
 * @brief Burst-read N bytes from the GYROSCOPE (no dummy byte).
 *
 * Total transfer: (1 addr + N data) bytes.
 * Data starts at rx[1].
 */
void AP_InertialSensor_BMI088::_gyro_read_burst(uint8_t reg,
                                                  uint8_t *buf,
                                                  uint8_t  n)
{
    const uint8_t frame_len = 1 + n;
    uint8_t tx[frame_len];
    uint8_t rx[frame_len];

    memset(tx, 0x00, frame_len);
    tx[0] = reg | BMI088Cfg::SPI_READ_BIT;

    _dev_gyro->transfer(tx, rx, frame_len);

    // rx[0] = echoed addr (discard), rx[1..] = data
    memcpy(buf, &rx[1], n);
}

// ═══════════════════════════════════════════════════════════════════════════
//  ACCELEROMETER INITIALISATION
//  Order is critical — follow the datasheet §4.3 power-up sequence exactly.
// ═══════════════════════════════════════════════════════════════════════════

bool AP_InertialSensor_BMI088::_init_accel()
{
    // Step 1: Soft-reset to bring chip to known state
    _accel_write_reg(BMI088Reg::Accel::SOFTRESET, BMI088Cfg::SOFTRESET_CMD);
    hal.scheduler->delay(50); // §4.3: wait ≥1 ms; 50 ms is conservative

    // Step 2: Dummy read — MANDATORY to switch accel out of I2C and into SPI
    //         mode after power-on or reset. Pull CS low, read anything.
    _accel_read_reg(BMI088Reg::Accel::CHIP_ID);
    hal.scheduler->delay(10);

    // Step 3: Verify chip identity
    const uint8_t chip_id = _accel_read_reg(BMI088Reg::Accel::CHIP_ID);
    if (chip_id != BMI088Cfg::ACC_CHIP_ID) {
        hal.console->printf("BMI088: Accel chip ID mismatch: 0x%02X (expected 0x%02X)\n",
                            chip_id, BMI088Cfg::ACC_CHIP_ID);
        return false;
    }
    hal.console->printf("BMI088: Accel detected (chip ID 0x%02X)\n", chip_id);

    // Step 4: Power on the accelerometer core (ACC_PWR_CTRL, §4.4.7)
    _accel_write_reg(BMI088Reg::Accel::PWR_CTRL, BMI088Cfg::ACC_PWR_CTRL_ON);
    hal.scheduler->delay(50); // §4.3: ≥450 µs after enable

    // Step 5: Set active mode (exit suspend, ACC_PWR_CONF §4.4.6)
    _accel_write_reg(BMI088Reg::Accel::PWR_CONF, BMI088Cfg::ACC_PWR_CONF_ACTIVE);
    hal.scheduler->delay(5);

    // Step 6: Configure ODR=1600 Hz, normal bandwidth (ACC_CONF §4.4.1)
    //         0xAC = [7:4]=0xA (normal BW), [3:0]=0xC (ODR 1600 Hz)
    _accel_write_reg(BMI088Reg::Accel::CONF, BMI088Cfg::ACC_CONF_1600HZ);
    hal.scheduler->delay(2);

    // Step 7: Set measurement range to ±6g (ACC_RANGE §4.4.2)
    _accel_write_reg(BMI088Reg::Accel::RANGE, BMI088Cfg::ACC_RANGE_6G);
    hal.scheduler->delay(2);

    // Step 8: Configure INT1 as push-pull, active-high output (§4.4.10)
    //         0x0A = [3]=output enable, [1]=active-high, [0]=push-pull
    _accel_write_reg(BMI088Reg::Accel::INT1_IO_CONF, 0x0A);

    // Step 9: Map data-ready interrupt to INT1 pin (§4.4.14)
    //         0x04 = bit2 = acc_drdy → INT1
    _accel_write_reg(BMI088Reg::Accel::INT1_INT2_MAP, 0x04);
    hal.scheduler->delay(2);

    // Step 10: Read ACC_ERR_REG — must be 0x00 to confirm clean init
    const uint8_t err = _accel_read_reg(BMI088Reg::Accel::ERR_REG);
    if (err != 0x00) {
        hal.console->printf("BMI088: Accel init error flags: 0x%02X\n", err);
        return false;
    }

    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  GYROSCOPE INITIALISATION
// ═══════════════════════════════════════════════════════════════════════════

bool AP_InertialSensor_BMI088::_init_gyro()
{
    // Step 1: Soft-reset
    _gyro_write_reg(BMI088Reg::Gyro::SOFTRESET, BMI088Cfg::SOFTRESET_CMD);
    hal.scheduler->delay(30); // §5.3: ≥30 ms after gyro reset

    // Step 2: Verify chip identity
    const uint8_t chip_id = _gyro_read_reg(BMI088Reg::Gyro::CHIP_ID);
    if (chip_id != BMI088Cfg::GYR_CHIP_ID) {
        hal.console->printf("BMI088: Gyro chip ID mismatch: 0x%02X (expected 0x%02X)\n",
                            chip_id, BMI088Cfg::GYR_CHIP_ID);
        return false;
    }
    hal.console->printf("BMI088: Gyro detected (chip ID 0x%02X)\n", chip_id);

    // Step 3: Ensure normal power mode (exit any suspend/fast-powerup)
    _gyro_write_reg(BMI088Reg::Gyro::LPM1, BMI088Cfg::GYR_PM_NORMAL);
    hal.scheduler->delay(5);

    // Step 4: Set range ±2000°/s (GYR_RANGE §5.4.1)
    _gyro_write_reg(BMI088Reg::Gyro::RANGE, BMI088Cfg::GYR_RANGE_2000DPS);
    hal.scheduler->delay(1);

    // Step 5: Set ODR=2000 Hz, filter BW=523 Hz (GYR_BANDWIDTH §5.4.2)
    //         0x00 = highest performance — ideal for flight controller loops
    _gyro_write_reg(BMI088Reg::Gyro::BANDWIDTH, BMI088Cfg::GYR_BW_2000_523);
    hal.scheduler->delay(1);

    // Step 6: Enable new-data interrupt on INT3 pin (GYR_INT_CTRL §5.4.5)
    //         0x80 = bit7 = int_en_1 (new data interrupt enable)
    _gyro_write_reg(BMI088Reg::Gyro::INT_CTRL, 0x80);

    // Step 7: Configure INT3 as push-pull, active-high (§5.4.6)
    //         0x01 = [0]=int3_od (0=push-pull), [1]=int3_lvl (0=active-high)
    _gyro_write_reg(BMI088Reg::Gyro::INT3_INT4_IO, 0x01);

    // Step 8: Map data-ready interrupt to INT3 (§5.4.7)
    //         0x01 = int3_data → data ready
    _gyro_write_reg(BMI088Reg::Gyro::INT3_INT4_MAP, 0x01);
    hal.scheduler->delay(1);

    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  TEMPERATURE READ
//  BMI088 onboard temperature sensor (accel die), registers 0x22–0x23.
//  Resolution: 0.125°C/LSB, range: -40°C to +85°C (§4.5)
// ═══════════════════════════════════════════════════════════════════════════

float AP_InertialSensor_BMI088::_read_temperature()
{
    uint8_t raw[2] = {};
    // Temperature is in accel address space — needs dummy byte on read
    uint8_t buf[4] = {};
    uint8_t tx[4] = { static_cast<uint8_t>(
        BMI088Reg::Accel::TEMP_MSB | BMI088Cfg::SPI_READ_BIT), 0, 0, 0 };
    _dev_accel->transfer(tx, buf, 4);
    raw[0] = buf[2]; // MSB (discard dummy at buf[1])
    raw[1] = buf[3]; // LSB

    // Combine into 11-bit signed value
    // temp_raw11 = (TEMP_MSB[7:0] << 3) | (TEMP_LSB[7:5] >> 5)
    int16_t temp_raw = static_cast<int16_t>((raw[0] << 3) | (raw[1] >> 5));

    // Convert from unsigned 11-bit to signed 11-bit (§4.5.1)
    if (temp_raw > 1023) {
        temp_raw -= 2048;
    }

    // Scale: 1 LSB = 0.125°C, offset: 23°C at zero
    return static_cast<float>(temp_raw) * 0.125f + 23.0f;
}

// ═══════════════════════════════════════════════════════════════════════════
//  GYRO ZERO-BIAS CALIBRATION
//  Average GYRO_CALIB_SAMPLES readings at startup (chip must be stationary).
//  Bias is stored in _gyro_bias[] and subtracted from every reading.
// ═══════════════════════════════════════════════════════════════════════════

void AP_InertialSensor_BMI088::_calibrate_gyro_bias()
{
    hal.console->printf("BMI088: Calibrating gyro bias (%u samples)...\n",
                        BMI088Cfg::GYRO_CALIB_SAMPLES);

    double sum[3] = {0.0, 0.0, 0.0};

    for (uint32_t i = 0; i < BMI088Cfg::GYRO_CALIB_SAMPLES; i++) {
        uint8_t raw[6] = {};
        _gyro_read_burst(BMI088Reg::Gyro::RATE_X_LSB, raw, 6);

        const int16_t x = static_cast<int16_t>((raw[1] << 8) | raw[0]);
        const int16_t y = static_cast<int16_t>((raw[3] << 8) | raw[2]);
        const int16_t z = static_cast<int16_t>((raw[5] << 8) | raw[4]);

        sum[0] += x;
        sum[1] += y;
        sum[2] += z;

        hal.scheduler->delay(1); // 1 ms between samples → ~1000 Hz effective
    }

    _gyro_bias[0] = static_cast<float>(sum[0] / BMI088Cfg::GYRO_CALIB_SAMPLES)
                    * _gyro_scale;
    _gyro_bias[1] = static_cast<float>(sum[1] / BMI088Cfg::GYRO_CALIB_SAMPLES)
                    * _gyro_scale;
    _gyro_bias[2] = static_cast<float>(sum[2] / BMI088Cfg::GYRO_CALIB_SAMPLES)
                    * _gyro_scale;

    hal.console->printf("BMI088: Gyro bias (rad/s): X=%.6f Y=%.6f Z=%.6f\n",
                        _gyro_bias[0], _gyro_bias[1], _gyro_bias[2]);
}

// ═══════════════════════════════════════════════════════════════════════════
//  TOP-LEVEL SENSOR INIT (called by probe())
// ═══════════════════════════════════════════════════════════════════════════

bool AP_InertialSensor_BMI088::_init_sensor()
{
    // Set SPI clock speed for init phase — datasheet allows up to 10 MHz
    // Use a conservative 1 MHz during init, switch to full speed after
    _dev_accel->set_speed(AP_HAL::Device::SPEED_LOW);
    _dev_gyro->set_speed(AP_HAL::Device::SPEED_LOW);

    if (!_init_accel()) {
        return false;
    }
    if (!_init_gyro()) {
        return false;
    }

    // Switch to high-speed SPI for data acquisition
    _dev_accel->set_speed(AP_HAL::Device::SPEED_HIGH);
    _dev_gyro->set_speed(AP_HAL::Device::SPEED_HIGH);

    // Read temperature immediately after init
    _temp_celsius = _read_temperature();
    hal.console->printf("BMI088: Temperature at boot: %.1f°C\n", _temp_celsius);

    // Calibrate gyro zero-rate bias (chip must be stationary at this point)
    _calibrate_gyro_bias();

    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
//  start() — called after probe() succeeds
//  Registers this driver with the AP_InertialSensor framework and sets up
//  the periodic data accumulation timer.
// ═══════════════════════════════════════════════════════════════════════════

void AP_InertialSensor_BMI088::start()
{
    // Register accelerometer and gyroscope with the sensor framework
    _accel_instance = _imu.register_accel(1600, _dev_accel->get_bus_id_devtype(
                                          DEVTYPE_BMI088));
    _gyro_instance  = _imu.register_gyro(2000, _dev_gyro->get_bus_id_devtype(
                                          DEVTYPE_BMI088));

    // Set physical sensor orientation (modify per board mounting)
    set_accel_orientation(_accel_instance, ROTATION_NONE);
    set_gyro_orientation(_gyro_instance,   ROTATION_NONE);

    // Register periodic callback: _accumulate() is called from timer context
    // at 2000 Hz to match gyro ODR
    _dev_gyro->register_periodic_callback(
        500, // period in µs (500 µs = 2000 Hz)
        FUNCTOR_BIND_MEMBER(&AP_InertialSensor_BMI088::_accumulate, void));
}

// ═══════════════════════════════════════════════════════════════════════════
//  _accumulate() — called from TIMER CONTEXT at 2000 Hz
//  Reads both sensors via SPI burst, scales the data, and pushes samples
//  into the AP_InertialSensor ring buffers.
//
//  IMPORTANT: This runs in interrupt/timer context — no dynamic allocation,
//  no blocking calls, no hal.console output.
// ═══════════════════════════════════════════════════════════════════════════

void AP_InertialSensor_BMI088::_accumulate()
{
    // ── Read ACCELEROMETER (6 bytes, burst from DATA_X_LSB) ──────────────
    {
        uint8_t raw[6] = {};
        _accel_read_burst(BMI088Reg::Accel::DATA_X_LSB, raw, 6);

        // Data is little-endian (LSB first), 16-bit two's complement
        const int16_t ax = static_cast<int16_t>((raw[1] << 8) | raw[0]);
        const int16_t ay = static_cast<int16_t>((raw[3] << 8) | raw[2]);
        const int16_t az = static_cast<int16_t>((raw[5] << 8) | raw[4]);

        // Scale to m/s², push to framework
        const Vector3f accel(
            static_cast<float>(ax) * _accel_scale,
            static_cast<float>(ay) * _accel_scale,
            static_cast<float>(az) * _accel_scale
        );

        _rotate_and_correct_accel(_accel_instance, accel);
        _notify_new_accel_raw_sample(_accel_instance, accel);
    }

    // ── Read GYROSCOPE (6 bytes, burst from RATE_X_LSB) ─────────────────
    {
        uint8_t raw[6] = {};
        _gyro_read_burst(BMI088Reg::Gyro::RATE_X_LSB, raw, 6);

        // Little-endian, 16-bit two's complement
        const int16_t gx = static_cast<int16_t>((raw[1] << 8) | raw[0]);
        const int16_t gy = static_cast<int16_t>((raw[3] << 8) | raw[2]);
        const int16_t gz = static_cast<int16_t>((raw[5] << 8) | raw[4]);

        // Scale to rad/s and subtract calibrated zero-rate bias
        const Vector3f gyro(
            static_cast<float>(gx) * _gyro_scale - _gyro_bias[0],
            static_cast<float>(gy) * _gyro_scale - _gyro_bias[1],
            static_cast<float>(gz) * _gyro_scale - _gyro_bias[2]
        );

        _rotate_and_correct_gyro(_gyro_instance, gyro);
        _notify_new_gyro_raw_sample(_gyro_instance, gyro);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  update() — called from main sensor task
//  Drains the ring buffers and makes data available to the flight controller.
// ═══════════════════════════════════════════════════════════════════════════

bool AP_InertialSensor_BMI088::update()
{
    update_accel(_accel_instance);
    update_gyro(_gyro_instance);

    // Optionally refresh temperature every N calls (not time-critical)
    if ((_update_count++ % 2000) == 0) { // ~every 1 second at 2000 Hz
        _temp_celsius = _read_temperature();
        _publish_temperature(_accel_instance, _temp_celsius);
    }

    return true;
}
