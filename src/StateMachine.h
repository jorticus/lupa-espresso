#pragma once

#include <stdint.h>

namespace State {
    
    typedef struct {
        unsigned long start_brew_time;
        unsigned long end_brew_time;
        float preinfuse_volume;
        float total_volume;
        // float avg_target_error;

        float avg_brew_pressure;
        int brew_pressure_avg_count;
    } BrewStats;

    enum class MachineState {
        Off,
        Init,
        Preheat,
        Ready,
        Fault,
        Brewing,
        PostBrew,
        FirmwareUpdate,
        Sleep,
        Tuning,
        FillTank,
        StabilizePressure,
        SensorTest,
        UiTest
    };

    enum class FaultState {
        NoFault,
        LowWater,
        OverTemp,
        SensorFailure,
        FailsafeRecovery,
        SoftwarePanic,
        NotHeating,
        FirmwareUpdateFailure
    };

    struct Snapshot {
        MachineState machine_state;
        FaultState fault_state;
        const char* fault_message;
        BrewStats brew_stats;
    };

    /// @brief Atomically copy the UI state, active fault, and brew statistics.
    Snapshot getSnapshot();

    /// @brief Set the UI state, changing what is shown
    void setState(MachineState state);

    MachineState getState();

    const char* toString(MachineState state);
    const char* toString(FaultState state);

    /// @brief Set a fault state
    void setFault(FaultState fault, const char* msg = nullptr);

    /// @brief Set power control state
    /// @param pwr On/off
    void setPowerControl(bool pwr);

    /// @brief Start the existing boiler fill pump/solenoid sequence.
    void beginFillTankCycle();

    /// @brief Stop the boiler fill pump/solenoid sequence.
    void stopFillTankCycle();

    /// @brief Update internal UI state machine
    void processState();

}