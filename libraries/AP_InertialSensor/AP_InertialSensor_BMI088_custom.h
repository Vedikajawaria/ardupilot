/**
 * @file AP_InertialSensor_BMI088.h
 * @brief C++ header for Bosch BMI088 IMU — ArduPilot backend
 *
 * Provides:
 *   - Full register map (namespaced to avoid collisions)
 *   - All configuration constants with datasheet references
 *   - Class declaration for AP_InertialSensor_Backend subclass
 *
 * Author:  Your Name
 * License: GPLv3
 */

#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InertialSensor/AP_InertialSensor_Backend.h>

/**
 * @class AP_InertialSensor_BMI088
 * @brief ArduPilot InertialSensor backend for the Bosch BMI088 6-axis IMU.
 *
 * The BMI088 contains two independent sensor cores sharing a common package:
 *   - Accelerometer: ±3/6/12/24g range, up to 1600 Hz ODR, 16-bit
 *   - Gyroscope:     ±125..2000°/s range, up to 2000 Hz ODR, 16-bit
 *
 * Each core has its own SPI chip-select line and register address space.
 * The accelerometer requires a mandatory dummy byte on every SPI read
 * (§6.1.2 of BST-BMI088-DS001). The gyroscope does not.
 *
 * Usage:
 * @code
 *   auto *sensor = AP_InertialSensor_BMI088::probe(
 *       imu,
 *       hal.spi->get_device("bmi088_accel"),
 *       hal.spi->get_device("bmi088_gyro"));
 *   sensor->start();
 * @endcode
 */
class AP_InertialSensor_BMI088 : public AP_InertialSensor_Backend
{
public:
    /**
     * @brief Factory method — attempt to detect and initialise the BMI088.
     * @param imu       Reference to the AP_InertialSensor manager
     * @param dev_accel SPI device handle for the accelerometer CS line
     * @param dev_gyro  SPI device handle for the gyroscope CS line
     * @return Pointer to initialised driver, or nullptr if chip not found
     */
    static AP_InertialSensor_Backend *probe(
        AP_InertialSensor &imu,
        AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_accel,
        AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_gyro);

    /**
     * @brief Start periodic data acquisition.
     *        Registers a 2000 Hz timer callback for accumulating samples.
     *        Must be called after probe() succeeds.
     */
    void start() override;

    /**
     * @brief Drain ring buffers and make latest samples available.
     *        Called from the main sensor task at the configured loop rate.
     * @return Always true (data always available after start())
     */
    bool update() override;

private:
    /**
     * @brief Private constructor — use probe() to create instances.
     */
    AP_InertialSensor_BMI088(
        AP_InertialSensor &imu,
        AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_accel,
        AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev_gyro);

    // ── Initialisation helpers ────────────────────────────────────────────
    bool  _init_sensor();    ///< Top-level init: calls accel + gyro init
    bool  _init_accel();     ///< Accel power-on sequence (§4.3)
    bool  _init_gyro();      ///< Gyro power-on sequence (§5.3)
    void  _calibrate_gyro_bias(); ///< Average 1000 samples for zero-rate bias

    // ── Data acquisition (runs in timer ISR context) ──────────────────────
    void  _accumulate();     ///< Burst-read both sensors, push to framework

    // ── Temperature ───────────────────────────────────────────────────────
    float _read_temperature(); ///< Read 11-bit temp from accel die (§4.5)

    // ── Low-level SPI helpers — ACCELEROMETER ────────────────────────────
    // Note: Every accel read discards one dummy byte (see §6.1.2)
    uint8_t _accel_read_reg(uint8_t reg);
    void    _accel_write_reg(uint8_t reg, uint8_t value);
    void    _accel_read_burst(uint8_t reg, uint8_t *buf, uint8_t n);

    // ── Low-level SPI helpers — GYROSCOPE ────────────────────────────────
    // No dummy byte required for gyroscope reads
    uint8_t _gyro_read_reg(uint8_t reg);
    void    _gyro_write_reg(uint8_t reg, uint8_t value);
    void    _gyro_read_burst(uint8_t reg, uint8_t *buf, uint8_t n);

    // ── Member variables ──────────────────────────────────────────────────
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> _dev_accel; ///< SPI device: accelerometer
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> _dev_gyro;  ///< SPI device: gyroscope

    uint8_t _accel_instance; ///< Instance ID registered with AP_InertialSensor
    uint8_t _gyro_instance;  ///< Instance ID registered with AP_InertialSensor

    float _accel_scale;      ///< m/s² per raw LSB (depends on range setting)
    float _gyro_scale;       ///< rad/s per raw LSB (depends on range setting)

    float _gyro_bias[3];     ///< Calibrated zero-rate bias [X, Y, Z] in rad/s
    float _temp_celsius;     ///< Last temperature reading from onboard sensor

    uint32_t _update_count;  ///< Counter for throttling temperature updates
};
