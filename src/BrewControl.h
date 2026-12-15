#pragma once

#include <string>
#include <vector>
#include <stdint.h>

/// @brief Grouphead pressure control loop
namespace BrewControl {

    enum class BrewProfile : uint8_t {
        /// @brief Standard shot: full-duty fill, 4 bar handoff, then pressure regulation.
        Standard = 0,
        FixedPressure = 1,
        FixedFlow = 2,
        Dynamic = 3,
    };

    typedef struct {
        float deviation;
        float effort;
        float conductance;
        float pressure_target;
        float dP;
        float u;
        bool collapsed;
        bool stable;
    } BrewMetrics;

    /// @brief Cascade shot phase (two-stage preinfusion).
    enum class ShotPhase : uint8_t {
        Inactive = 0,
        Fill = 1,
        Regulate = 2,
    };

    /// @brief Latest live control tick for real-time telemetry and the web dashboard.
    /// This is not shot history; completed-shot consumers should use getLastShotSummary().
    struct ControlObservation {
        uint64_t timestamp_us;
        uint32_t dt_us;
        uint32_t execution_us;
        uint32_t sequence;
        uint32_t overrun_total;
        float setpoint;         ///< brew target pressure (bar)
        float command;          ///< instantaneous tracked command (preinfusion/brew), bar
        float measured_pressure; ///< pressure seen by this control tick (bar)
        float feasible_ref;     ///< cascade controller feasible reference r, bar
        float compliance;       ///< online compliance estimate C_hat, mL/bar
        float conductance;      ///< online conductance estimate G_hat, mL/s/bar
        float duty;             ///< applied pump duty [0,1]
        uint8_t profile;
        uint8_t phase;          ///< ShotPhase
        uint8_t submode;        ///< REGULATE sub-mode: 0 = pressure, 1 = flow
        bool active;
    };

    /// @brief Post-shot summary for Home Assistant barista sensors (filled at brew end).
    struct ShotSummary {
        bool valid;                 ///< a shot has completed since boot
        float duration_s;           ///< lever-pull to release
        float preinfuse_s;          ///< open-loop fill duration
        float volume_ml;            ///< flow-inferred cup volume (proxy, not gravimetric)
        float peak_pressure_bar;
        float avg_pressure_bar;     ///< mean over the regulated portion
        float avg_conductance;      ///< mean online G_hat (puck resistance) over the shot
        float avg_pump_effort_pct;  ///< mean applied pump duty during regulation, percent
        bool channeled;             ///< channeling detected (flow >> G_hat*P sustained)
        bool pump_saturated;        ///< pump ran at ~full duty a sustained fraction (too tight/open)
    };

    /// @brief Set the active pressure target.
    void setPressure(float sp);

    /// @brief Set the active flow target.
    void setFlowRate(float sp);

    /// @brief Disable the pump output until setPressure or setFlowRate is called again
    void disableOutput();

    /// @brief End the brew regardless of whether the lever is still pulled
    void endBrew();

    /// @brief Initialize control loop parameters
    void initControlLoop();

    /// @brief Trigger next tick of the control loop
    void notifyTick();

    /// @brief Start brew profiling (activate pump)
    void start();

    /// @brief Stop brew profiling (deactivate pump)
    void stop();

    /// @brief Whether the profile is complete
    /// @return true if the profile has finished (shot has been completed)
    bool isProfileComplete();

    /// @brief Get the selected brew profile category.
    BrewProfile getSelectedProfile();

    /// @brief Get every profile name accepted by setProfile().
    std::vector<std::string> getAvailableProfiles();

    /// @brief Set the canonical brew profile to use when lever is pulled.
    bool setProfile(const std::string& profileName);

    /// @brief Get the current brew profile as a string, including dynamic profiles
    std::string getProfileString();

    /// @brief Return the average delta between the process target and actual value (pressure or flowrate),
    // to determine how closely the shot tracked the desired profile (lower = better)
    // float getTargetError();
    BrewMetrics getMetrics();

    /// @brief Return the current pressure or flow setpoint.
    float getCurrentSetpoint();

    /// @brief Atomically copy timing and state from the latest control tick.
    ControlObservation getControlObservation();

    /// @brief Summary of the most recent completed shot (for Home Assistant barista sensors).
    ShotSummary getLastShotSummary();

    /// @brief Run a tick of the control loop
    void processControlLoop();
}
