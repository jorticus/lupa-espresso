#include <array>
#include <span>
#include "BrewControl.h"
#include "BrewProfiles.h"
#include "MqttParamManager.h"

using namespace ProfileDefs;

namespace BrewControl {
    // User controlled pressure/flowrate targets
    extern MqttParam::Parameter<float> param_brewPressure;
    extern MqttParam::Parameter<float> param_brewFlowRate;
}

// static const std::array<Stage, 1> s_profileFlatPressure = {
//     SetPressure(BrewControl::param_brewPressure)
// };

// static const std::array<Stage, 1> s_profileFlatFlowRate = {
//     SetFlowRate(BrewControl::param_brewFlowRate)
// };


// Londinium (Light & Dark roast, 1:2 ratio)
// 3 bar, until drops appear (assuming typically 5 seconds)
// ramp to 9 bar until last 3rd
// 6 bar finish
static const std::array<Stage, 5> s_profileLondinium = {
    SetFlowRate(3.0f),
    WaitUntil(5.0f),
    RampPressure(9.0f, 1.0f),
    WaitUntil(20.0f),
    SetPressure(6.0f)
};


// Blooming espresso (grind finer, 1:2, 1:2.5 ratio)
// 6 bar preinfusion, cut flow, then soak.
// NOTE: WaitUntil takes ABSOLUTE profile-time (seconds since stage machine start), NOT a relative
// duration. So SetPressure(6)+WaitUntil(5) prewets to t=5 s, PumpOff cuts flow, and WaitUntil(15)
// soaks (pump off) only until t=15 s, a roughly 10 s soak. For the ~30 s soak the
// header/roast notes describe, raise this to WaitUntil(35.0f) -- left at 15 s as the shipped default;
// it is an operator taste/roast choice, so it is not changed blind here.
// 8-9 bar
static const std::array<Stage, 5> s_profileBloom = {
    SetPressure(6.0f),
    WaitUntil(5.0f),
    PumpOff(), // Cut flow
    WaitUntil(15.0f), // ~10 s soak (absolute t=15 s); WaitUntil(35) would give the ~30 s soak
    SetPressure(BrewControl::param_brewPressure)
};

// Declining profile
// (Dark roast, 1:2 ratio or less, reduces astringency)
// 8-9 bar @ 7mL/s
// slowly taper off throughout the shot
// If we don't get up to the set pressure, profile will still decline over the shot
static const std::array<Stage, 3> s_profileDeclining = {
    SetPressure(BrewControl::param_brewPressure),  // Start at 9 Bar
    WaitUntil(5.0f),            // Wait for built-in preinfusion
    RampPressure(1.0f, -0.27f) // Ramp down to 1Bar (Aiming for total 30 sec)
};

// Slayer shot (1:2 - 1:3 ratio)
// preinfuse 1-2mL/s until pressure raises (not when drips appear)
// ramp up to 8-9 bars
// optionally taper to 6 bar
// Turn the pump OFF FIRST so the "wait for the system to depressurize" stage can
// actually reach P<2 -- with the pump left running at the preinfusion command it could never bleed
// down and the profile would stall. Pump-off is the safe direction; pressure bleeds via puck/OPV.
static const std::array<Stage, 7> s_profileSlayerShot = {
    PumpOff(), // Cut flow so the system can depressurize (safe; bleeds via puck/OPV)
    Conditional([](auto& state) { return state.currPressure < 2.0f; }), // Wait for lever to depressurize system
    SetFlowRate(2.0f),
    Conditional([](auto& state) { return state.currPressure >= 3.0f; }),
    RampPressure(9.0f, +1.0f), // Ramp up to 9 Bar @ 1 Bar/sec (0.1Bar / 100ms)
    WaitUntil(10.0f), // 25 sec?
    RampPressure(6.0f, -1.0f), // Ramp down to 6 Bar
};

// Allonge (1:5 - 1:7 ratio) - Filter style (light roasts, grind coarser)
// Preinfuse for 3-6 sec
// Peak 8 bar @ 4.5mL/s
// Continue 4.5mL/s for 35-40s
static const std::array<Stage, 5> s_profileAllonge = {
    SetPressure(3.0f),
    WaitUntil(3),
    // SetPressure(8.0f),
    SetFlowRate(4.5f),
    WaitUntil(40),
    EndBrew()
};

/// @brief Strings to show in UI selector
static const ProfilesList s_profiles = {
    { "Londinium",  s_profileLondinium },
    { "Bloom",      s_profileBloom },
    { "Declining",  s_profileDeclining },
    { "Slayer",     s_profileSlayerShot },
    { "Allonge",    s_profileAllonge },
};

const std::vector<std::string> BrewProfiles::getProfileNames() {
    std::vector<std::string> vec;
    for (const auto& entry : s_profiles) {
        vec.push_back(std::get<0>(entry));
    }
    if (vec.empty()) {
        Debug.println("ERROR: Brew Profiles not yet intitialized");
    }
    return vec;
}

const ProfileDefs::ProfilesList& BrewProfiles::getProfiles() {
    return s_profiles;
}
