#pragma once

#include <stdint.h>
#include "BrewControl.h"
#include "IO.h"
#include "SensorSampler.h"
#include "MqttParamManager.h"
#include "Debug.h"

#include <functional>
#include <variant>
#include <string>
#include <span>
#include <tuple>


namespace ProfileDefs {

class State {
public:
    uint32_t timeElapsedMs;
    float dt_s;
    float currPressure;
    float setPressure;
    float currFlowRate;
    float setFlowRate;
};

/// @brief Stage base class for defining a brew profile
class StageBase {
public:
    /// @brief Exeucted when stage first triggered
    virtual void activate() const {
    }

    /// @brief Executed every PID step (~100ms)
    /// @param state Current state of the PID control loop
    /// @return Whether to advance to the next stage
    virtual bool step(const State& state) const {
        return true; // advance to next action by default
    }

    virtual void print() const { }
};

/// @brief Action to set the pressure.
/// Advances to next stage automatically.
class SetPressure : public StageBase {
public:
    SetPressure(float target) : 
        get_target{},
        target(target)
    { }

    SetPressure(MqttParam::Parameter<float>& param) : 
        get_target([&param]() -> float { return param.value(); }),
        target(NAN)
    { }

    void activate() const override {
        if (get_target) {
            BrewControl::setPressure(get_target());
        } else {
            BrewControl::setPressure(target);
        }
    }

    void print() const override { 
        Debug.printf("Set Pressure: %.1f\n", (get_target) ? get_target() : target);
    }

protected:
    std::function<float()> get_target;
    const float target;
};

/// @brief Action to set the flow rate
/// Advances to next stage automatically.
class SetFlowRate : public StageBase {
public:
    SetFlowRate(float target) : 
        get_target{},
        target(target)
    { }

    SetFlowRate(MqttParam::Parameter<float>& param) : 
        get_target([&param]() -> float { return param.value(); }),
        target(NAN)
    { }

    void activate() const override {
        if (get_target) {
            BrewControl::setFlowRate(get_target());
        } else {
            BrewControl::setFlowRate(target);
        }
    }

    void print() const override { 
        Debug.printf("Set Flow Rate: %.1f\n", (get_target) ? get_target() : target);
    }

protected:
    std::function<float()> get_target;
    const float target;
};

/// @brief Action to immediately turn the pump off
class PumpOff : public StageBase {
public:
    PumpOff() { }

    void activate() const override {
        BrewControl::disableOutput();

    }

    void print() const override { 
        Debug.println("Pump Off");
    }
};

/// @brief Action to ramp pressure up or down to the specified target value.
/// Advances to next stage automatically.
class RampPressure : public StageBase {
public:
    RampPressure(float target, float rate) :
        target(target),
        rate(rate)
        { }

    void activate() const override {
        // Seed the ramp from the CURRENT measured pressure, NOT the (possibly stale) global
        // pressure setpoint. After a flow stage the setpoint is still the retained brew-pressure
        // default (e.g. 10 bar), so for a rising ramp whose target is BELOW that default
        // (Londinium/Slayer ramp UP to 9) step() would immediately satisfy setPressure>=target and
        // JUMP straight to the target instead of ramping. Starting from the measured pressure makes
        // the ramp actually ramp. Floor avoids the setPressure(<=0)->disableOutput() side effect.
        float p0 = SensorSampler::getPressure();
        if (p0 < 0.3f) p0 = 0.3f;
        BrewControl::setPressure(p0);
    }

    bool step(const State& state) const override {
        if (
            ((rate > 0) && (state.setPressure >= target)) ||
            ((rate < 0) && (state.setPressure <= target))
        ) {
            BrewControl::setPressure(target);
            return true; // Advance stage
        }
        else {
            BrewControl::setPressure(state.setPressure + (rate * state.dt_s));
            return false; // Do not advance
        }
    }

    void print() const override { Debug.printf("Ramp Pressure to %.1f @ %.2f bar/s\n", target, rate); }

protected:
    const float target;
    const float rate;
};

/// @brief Conditional waiting until time has elapsed.
/// Blocks until condition is met.
class WaitUntil : public StageBase {
public:
    WaitUntil(uint32_t timestamp_sec) :
        timestamp_ms(timestamp_sec * 1000)
    { }

    bool step(const State& state) const override {
        return (state.timeElapsedMs >= this->timestamp_ms);
    }

    void print() const override { Debug.printf("Wait Until: %d ms\n", timestamp_ms); }

protected:
    const uint32_t timestamp_ms;
};

/// @brief Conditional waiting until preinfusion has completed (approximately).
/// Blocks until condition is met.
class WaitForPreinfuse : public StageBase {
public:
    WaitForPreinfuse()
    { }

    bool step(const State& state) const override {
        return true; // TODO...
    }

    void print() const override { Debug.printf("Wait Until: Preinfusion\n"); }
};

/// @brief Custom conditional using lambda function
/// Blocks until condition is met.
class Conditional : public StageBase {
public:
    Conditional(std::function<bool(const State& state)> conditional)
        : _conditional(conditional) { }

    bool step(const State& state) const override {
        return _conditional(state);
    }

    void print() const override { Debug.printf("Condition\n"); }

protected:
    const std::function<bool(const State& state)> _conditional;
};

/// @brief Indicate that the brew has finished, regardless of whether the lever is still pulled
class EndBrew : public StageBase {
public:
    EndBrew() { }

    void activate() const override {
        BrewControl::endBrew();
    }

    void print() const override { 
        Debug.println("End Brew");
    }
};

using Stage = std::variant<
    // Actions
    SetPressure,
    RampPressure,
    SetFlowRate,
    PumpOff,
    EndBrew,
    // Conditions
    WaitUntil,
    WaitForPreinfuse,
    Conditional
>;

using Profile = std::span<const Stage>;
using ProfilesList = std::vector<std::tuple<std::string, Profile>>;

}

namespace BrewProfiles {

    const std::vector<std::string> getProfileNames();
    const ProfileDefs::ProfilesList& getProfiles();

}
