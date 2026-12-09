#pragma once
#include <stddef.h>
#include <stdint.h>
#include "CaptureProtocol.h"

namespace Capture {

void initialize();
uint64_t bootId();

/// @brief Reserve the next telemetry ring slot for the single producer.
/// @return A zeroed, unpublished frame, or nullptr when another slot is reserved.
Frame* reserveFrame();

/// @brief Publish a previously reserved frame.
/// @return false if the frame is not the currently reserved slot.
bool commitFrame(Frame* frame);

/// @brief Copy and publish a completed frame.
void publishFrame(const Frame& frame);
bool popFrame(Frame& frame);
LatestStatus getLatestStatus();

bool startRecording(uint32_t maximum_duration_ms, CaptureStatus& status);
bool stopRecording(uint64_t run_id, CaptureStatus& status);
CaptureStatus getCaptureStatus();

bool popEvent(Event& event);

void noteNetworkDrop(uint32_t count = 1);
uint32_t networkDropTotal();
uint32_t producerOverrunTotal();
uint32_t currentSequence();
uint32_t oldestSequence();
void noteStateChange();

uint32_t crc32(const uint8_t* data, size_t size);
bool encodeFrame(const Frame& frame, uint8_t* output, size_t output_size);

void beginShot(uint32_t shot_id, uint8_t brew_profile, float brew_target_bar, uint64_t start_us);
void addShotSample(const ShotSample& sample);
void freezeShot(uint64_t end_us, uint32_t preinfuse_ms, float peak_pressure_bar,
                float final_volume_ml, uint8_t final_phase, ShotAbortReason reason);
bool hasShotSnapshot();
uint32_t lastShotId();
const uint8_t* getShotWire(size_t& length_out);

} // namespace Capture
