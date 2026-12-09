#pragma once

#include <driver/i2c_master.h>
#include <stdint.h>

/// @brief Interface for the machine's hardware.
namespace IO {

    /// @brief Initialize GPIO
    void initGpio();

    /// @brief Initialize PWM outputs
    void initPwm();

    /// @brief Handle inputs
    void process();

    /// @brief Put the machine into a safe configuration (heaters off, etc)
    void failsafe();

// Inputs

    /// @brief Water tank low sensor
    /// @return true if water tank is low
    bool isWaterTankLow();

    /// @brief Boiler tank low sensor
    /// @return true if boiler tank is low
    bool isBoilerTankLow();

    /// @brief Lever pull state
    /// @return true if lever is pulled
    bool isLeverPulled();

    /// @brief Brewing state
    /// @return true if water is flowing to the grouphead
    bool isBrewing();

// Outputs

    /// @brief Set heater power duty cycle
    /// @param duty Power between 0.0 and 1.0
    void setHeatPower(float duty);

    /// @brief Set heater power state immediately
    /// @param en Heater power on/off
    void setHeat(bool en);

    /// @brief Set pump state immediately (equivalent to setPumpDuty(0.0 : 1.0))
    /// @param en Pump on/off
    void setPump(bool en);

    /// @brief Set pump duty cycle
    /// @param duty Duty cycle between 0.0 and 1.0
    void setPumpDuty(float duty);

    /// @brief Set water fill solenoid state immediately
    /// @param en Solenoid on/off
    void setWaterFillSolenoid(bool en);

// Output State

    /// @brief Current heater power output
    /// @return Power between 0.0 and 1.0
    float getHeatPower();

    /// @brief Current heater state (on/off)
    /// reflects instantaneous state of the heater
    bool isHeaterOn();

// Peripheral Access

    extern i2c_master_bus_handle_t i2c_bus;
}