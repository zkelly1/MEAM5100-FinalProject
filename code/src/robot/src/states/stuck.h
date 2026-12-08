#pragma once

#include <cstdint>

#include <utility>

// Check displacement or heading over two seconds of the same commanded motion.
// Allow brief tracking jitter without declaring a stall.
// Vive positions are raw coordinate units, not millimeters.
constexpr uint32_t STUCK_CHECK_INTERVAL_MS = 2000;
constexpr float STUCK_CHECK_MIN_DISPLACEMENT = 30.0f;
constexpr float STUCK_CHECK_MIN_HEADING_CHANGE_DEGREES = 10.0f;
constexpr uint32_t STUCK_RECOVERY_TIME_MS = 3000;
constexpr std::pair<float, float> STUCK_RECOVERY_SPEED{-25.0f, -15.0f};

enum class StuckStatus : uint8_t { RECOVERING, FREED, NOT_RECOVERABLE };
extern const char *const STUCK_STATUS_STRS[3];

struct MotorInput;
struct WebReading;
struct PositionReading;
struct StaminaReading;
struct BeaconReading;
struct MotorReading;
struct ArmsReading;
struct DistanceReading;

void resetStuck();
bool checkBecameStuck(const MotorInput& sent, const PositionReading& position,
                      const StaminaReading& stamina, uint32_t nowMs);

StuckStatus stuck(const WebReading &webInput,
                     const PositionReading &position,
                     const StaminaReading &stamina,
                     const BeaconReading &beacon,
                     const MotorReading &motor,
                     const ArmsReading &arms,
                     const DistanceReading &distance,
                     bool calledAsSubstate = false);
