#pragma once

#include "value_array.h"

/// @brief Sensor sample collection and filtering
namespace SensorSampler {

    /// @brief Initialize sensors
    /// @return false if failed to initialize sensors
    bool initialize();

    /// @brief Begin sampling sensors
    void start();

    /// @brief Stop sampling sensors
    void stop();

    /// @brief Process incoming samples
    void process();

    /// @brief Current RTD1 heat-exchanger (HX) temperature.
    /// @return Temperature, in degC.
    float getHxTemperature();

    /// @brief Current RTD2 steam-boiler temperature.
    /// This shall be greater than or equal to the HX temperature.
    /// @return Temperature, in degC.
    float getBoilerTemperature();

    /// @brief Whether the HX temperature is at target and has stabilized.
    bool isTemperatureStabilized();

    /// @brief Estimated grouphead temperature derived from the HX temperature.
    /// @return Temperature, in degC.
    float getEstimatedGroupheadTemperature();

    /// @brief Current grouphead pressure.
    /// @return Pressure, in Bar.
    float getPressure();
    float getPressureUnfiltered();

    /// @brief Current input flow rate.
    /// @return Flow rate, in mL/s.
    float getFlowRate();

    /// @brief Whether water is currently flowing
    bool isFlowing();

    /// @brief Net group volume delivered to the head = integral of max(0, flow1 - flow2)
    /// (pump throughput minus OPV recirculation return).
    /// @return Volume, in mL.
    float getTotalFlowVolume();
    float getNetGroupVolume();

    /// @brief Current OPV-return flow rate (flow2 sensor).
    /// @return Flow rate, in mL/s.
    float getFlow2Rate();

    /// @brief Reset accumulated flow volume to zero.
    void resetFlowCounter();
    void resetFlowRateHistory();

    /// @brief Whether the RTD1/HX temperature reading is valid.
    bool isHxTemperatureValid();

    /// @brief Whether the RTD2/boiler temperature reading is valid.
    bool isBoilerTemperatureValid();

    /// @brief Whether the pressure reading is valid.
    /// @return true if valid, false if sensor error or out of range.
    bool isPressureValid();

    /// @brief Whether the flow-rate reading is valid.
    /// @return true if valid, false if sensor error or out of range.
    bool isFlowRateValid();

    static const int numSamples = 300;

    /// @brief Read-only access to the rolling RTD1/HX temperature history.
    const ValueArray<float, numSamples>& getHxTemperatureSamples();

    /// @brief Read-only access to the rolling RTD2/boiler temperature history.
    const ValueArray<float, numSamples>& getBoilerTemperatureSamples();

    /// @brief Read-only access to the rolling pressure history.
    const ValueArray<float, numSamples>& getPressureSamples();

    /// @brief Read-only access to the rolling flow-rate history.
    const ValueArray<float, numSamples>& getFlowSamples();

}
