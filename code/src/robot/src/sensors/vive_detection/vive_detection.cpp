#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include "../../../robot.h"
#include "vive_detection.h"
#include "../../data/vive_calibration.h"
#include "vive510.h"

constexpr double RADIANS_TO_DEGREES = 180.0 / 3.14159265358979323846;

PositionReading collectAveragePoseSample(const PositionReading &position, VivePoseSamples &samples,
                                        uint32_t nSamplesToCollect)
{
    PositionReading average{};

    // If we missed a reading, just return an invalid Position Reading to let the caller
    // know we haven't reached the target yet
    if (nSamplesToCollect == 0 || !position.readingsSynced || !position.allReadingsValid ||
        !std::isfinite(position.heading)) {
        return average;
    }

    // Wait for at least one receiver to update before we count another pair.
    if (samples.haveTimestamps && position.front.lastUpdateMs == samples.lastFrontUpdateMs &&
        position.back.lastUpdateMs == samples.lastBackUpdateMs) {
        return average;
    }

    samples.frontX += position.front.x;
    samples.frontY += position.front.y;
    samples.backX += position.back.x;
    samples.backY += position.back.y;
    ++samples.nValidSamples;

    if (samples.nValidSamples >= nSamplesToCollect) {
        // The direction from the back sum to the front sum is the same as the
        // direction between their averages. Use it before rounding the coordinates.
        const int64_t dx = static_cast<int64_t>(samples.frontX) - static_cast<int64_t>(samples.backX);
        const int64_t dy = static_cast<int64_t>(samples.frontY) - static_cast<int64_t>(samples.backY);
        if (dx != 0 || dy != 0) {
            average = position;
            const uint32_t count = samples.nValidSamples;
            average.front.x = (samples.frontX + count / 2) / count;
            average.front.y = (samples.frontY + count / 2) / count;
            average.back.x = (samples.backX + count / 2) / count;
            average.back.y = (samples.backY + count / 2) / count;
            average.heading = std::atan2(dy, dx) * RADIANS_TO_DEGREES;
        }

        // Start a fresh batch even if the two averages landed on the same point.
        samples = {};
    }

    samples.lastFrontUpdateMs = position.front.lastUpdateMs;
    samples.lastBackUpdateMs = position.back.lastUpdateMs;
    samples.haveTimestamps = true;
    return average;
}

std::pair<int, int> poseToAxlePosition(const PositionReading &pose)
{
    // First, find the midpoint between the receivers in field millimeters.
    const auto front = viveToFieldMm(pose.front.x, pose.front.y);
    const auto back = viveToFieldMm(pose.back.x, pose.back.y);
    double axleX = (front.first + back.first) / 2;
    double axleY = (front.second + back.second) / 2;

    // Rotate the midpoint-to-axle offset into field coordinates using the chassis heading.
    const double headingDegrees = viveRobotFieldHeading(pose.back.x, pose.back.y,
                                                        pose.front.x, pose.front.y);
    const double headingRadians = headingDegrees / RADIANS_TO_DEGREES;
    axleX += VIVE_MIDPOINT_TO_AXLE_FORWARD_MM * std::cos(headingRadians)
           - VIVE_MIDPOINT_TO_AXLE_LEFT_MM * std::sin(headingRadians);
    axleY += VIVE_MIDPOINT_TO_AXLE_FORWARD_MM * std::sin(headingRadians)
           + VIVE_MIDPOINT_TO_AXLE_LEFT_MM * std::cos(headingRadians);

    // If the calculated axle position is outside the field, we can't use it as a waypoint.
    if (!std::isfinite(axleX) || !std::isfinite(axleY) ||
        axleX < 0 || axleX > MAP_FIELD_LENGTH_MM || axleY < 0 || axleY > MAP_FIELD_WIDTH_MM) {
        return {0, 0};
    }

    // Convert back to the same raw Vive coordinates we use for navigation goals.
    const auto raw = projectVivePoint(UNIT_TO_VIVE, axleX / MAP_FIELD_LENGTH_MM, axleY / MAP_FIELD_WIDTH_MM);
    if (!std::isfinite(raw.first) || !std::isfinite(raw.second)) {
        return {0, 0};
    }

    return {std::lround(raw.first), std::lround(raw.second)};
}

// The simulator supplies its own setupVive() and readPosition().
#if !defined(TEAM12_SIMULATION) || !TEAM12_SIMULATION

// We use 2 vive sensors, one at the front and one at the back of our robot
static Vive510 viveFront(VIVE_FRONT_PIN);
static Vive510 viveBack(VIVE_BACK_PIN);

// Sort a copy so the history retains its insertion order. During startup,
// use only populated entries, averaging the middle two for even counts.
static uint16_t medianCoordinate(const uint16_t *samples, uint8_t count)
{
    uint16_t sorted[VIVE_FILTER_SIZE];
    for (uint8_t i = 0; i < count; ++i) {
        sorted[i] = samples[i];
        for (uint8_t j = i; j > 0 && sorted[j] < sorted[j - 1]; --j) {
            const uint16_t value = sorted[j];
            sorted[j] = sorted[j - 1];
            sorted[j - 1] = value;
        }
    }
    if (count % 2 == 0) {
        return (static_cast<uint32_t>(sorted[count / 2 - 1]) + sorted[count / 2]) / 2;
    }
    return sorted[count / 2];
}

// Set up the vive sensors
void setupVive()
{
    viveFront.begin();
    viveBack.begin();
}

static bool readReceiver(Vive510 &vive, ViveHistory &history, ViveReading &reading)
{
    if (vive.status() == VIVE_RECEIVING) {
        // Get the coordinates and the time of each sweep from the receiver.
        uint16_t x, y;
        uint32_t xSweepUs, ySweepUs;
        if (!vive.readCoordinates(x, y, xSweepUs, ySweepUs)) {
            return false;
        }

        // Use the older sweep to check the age of the coordinate pair.
        const uint32_t currentTimeUs = micros();
        const uint32_t ageUs = std::max(currentTimeUs - xSweepUs, currentTimeUs - ySweepUs);
        if (ageUs >= VIVE_READING_TIMEOUT * 1000UL) {
            history = ViveHistory{};
            reading.valid = false;
            return false;
        }

        // Wait for both axes to update before adding a sample to the median filter.
        if (history.count > 0 && (history.xSweepUs == xSweepUs || history.ySweepUs == ySweepUs)) {
            return reading.valid;
        }
        history.xSweepUs = xSweepUs;
        history.ySweepUs = ySweepUs;

        // Keep the previous reading if either coordinate is outside the map.
        if (x < VIVE_MIN_COORD || x > VIVE_MAX_COORD ||
            y < VIVE_MIN_COORD || y > VIVE_MAX_COORD) {
            return false;
        }

        history.x[history.next] = x;
        history.y[history.next] = y;
        history.next = (history.next + 1) % VIVE_FILTER_SIZE;
        if (history.count < VIVE_FILTER_SIZE) {
            ++history.count;
        }

        reading.x = medianCoordinate(history.x, history.count);
        reading.y = medianCoordinate(history.y, history.count);
        reading.valid = true;
        reading.lastUpdateMs = millis() - ageUs / 1000;
        return true;
    } else {
        // Start a new history when we have to sync the receiver again.
        history = ViveHistory{};
        vive.sync(5);
        return false;
    }
}

// Point from the back receiver toward the front receiver to get orientation.
static float calculate_heading(const ViveReading &front, const ViveReading &back)
{
    // Convert before subtracting so negative differences stay signed.
    const float dx = static_cast<float>(front.x) - static_cast<float>(back.x);
    const float dy = static_cast<float>(front.y) - static_cast<float>(back.y);
    if (dx == 0.0f && dy == 0.0f) {
        return NAN;  
    }
    
    // atan2f returns radians, convert to degrees for the returned heading.
    return atan2f(dy, dx) * static_cast<float>(RADIANS_TO_DEGREES);
}

static bool viveReadingExpired(const ViveReading &reading, uint32_t nowMs)
{
    return nowMs - reading.lastUpdateMs >= VIVE_READING_TIMEOUT;
}

// Physical front/back receiver baseline from the measured chassis geometry.
static bool validSpacing(const ViveReading &front, const ViveReading &back)
{
    const auto frontMm = viveToFieldMm(front.x, front.y);
    const auto backMm = viveToFieldMm(back.x, back.y);
    const double spacingMm = std::hypot(frontMm.first - backMm.first, frontMm.second - backMm.second);
    return std::fabs(spacingMm - VIVE_RECEIVER_SPACING_MM) <= VIVE_SPACING_TOLERANCE_MM;
}

static void updateFilteredPosition(PositionReading &readingFiltered, const PositionReading &readingRaw,
                                   bool bothAccepted, uint32_t nowMs)
{
    static PositionReading samples[VIVE_POSITION_SAMPLE_COUNT]{};
    static unsigned count = 0;
    static unsigned next = 0;

    // Clear the history when either receiver in the last accepted pair goes stale.
    const PositionReading &latest = samples[(next + VIVE_POSITION_SAMPLE_COUNT - 1) % VIVE_POSITION_SAMPLE_COUNT];
    if (count && (viveReadingExpired(latest.front, nowMs) || viveReadingExpired(latest.back, nowMs))) {
        count = 0;
        readingFiltered = PositionReading{};
    }

    // If either receiver missed this poll, we can keep the last position until it expires.
    // Only mark the readings as synced once we have checked both receivers.
    readingFiltered.readingsSynced = false;
    if (!bothAccepted || viveReadingExpired(readingRaw.front, nowMs) || viveReadingExpired(readingRaw.back, nowMs)) {
        return;
    }

    // If both timestamps match, we already used these sweeps in the average.
    if (count && readingRaw.front.lastUpdateMs == latest.front.lastUpdateMs &&
                 readingRaw.back.lastUpdateMs == latest.back.lastUpdateMs) {
        readingFiltered.readingsSynced = readingFiltered.allReadingsValid;
        return;
    }

    // Check the distance between the receivers before adding this pair to the history.
    if (!validSpacing(readingRaw.front, readingRaw.back)) {
        return;
    }

    samples[next].front = readingRaw.front;
    samples[next].back = readingRaw.back;
    next = (next + 1) % VIVE_POSITION_SAMPLE_COUNT;
    if (count < VIVE_POSITION_SAMPLE_COUNT) {
        ++count;
    }

    // Once the history is full, next points to the oldest pair. Checking its two
    // timestamps tells us whether the whole average fits inside our time window.
    const PositionReading &oldest = samples[next];
    if (count < VIVE_POSITION_SAMPLE_COUNT || nowMs - oldest.front.lastUpdateMs > VIVE_POSITION_WINDOW_MS ||
                               nowMs - oldest.back.lastUpdateMs > VIVE_POSITION_WINDOW_MS) {
        readingFiltered = PositionReading{};
        return;
    }

    uint32_t frontX = 0, frontY = 0;
    uint32_t backX = 0, backY = 0;
    for (const PositionReading &sample : samples) {
        frontX += sample.front.x;
        frontY += sample.front.y;
        backX += sample.back.x;
        backY += sample.back.y;
    }
    // Keep the timestamps from the newest pair and round each average to a whole Vive coordinate.
    readingFiltered.front = readingRaw.front;
    readingFiltered.back = readingRaw.back;
    readingFiltered.front.x = (frontX + VIVE_POSITION_SAMPLE_COUNT / 2) / VIVE_POSITION_SAMPLE_COUNT;
    readingFiltered.front.y = (frontY + VIVE_POSITION_SAMPLE_COUNT / 2) / VIVE_POSITION_SAMPLE_COUNT;
    readingFiltered.back.x = (backX + VIVE_POSITION_SAMPLE_COUNT / 2) / VIVE_POSITION_SAMPLE_COUNT;
    readingFiltered.back.y = (backY + VIVE_POSITION_SAMPLE_COUNT / 2) / VIVE_POSITION_SAMPLE_COUNT;

    // A fast turn can bring the two averaged positions too close together.
    if (validSpacing(readingFiltered.front, readingFiltered.back)) {
        readingFiltered.heading = calculate_heading(readingFiltered.front, readingFiltered.back);
        readingFiltered.allReadingsValid = true;
        readingFiltered.readingsSynced = true;
    } else {
        readingFiltered = PositionReading{};
    }
}

PositionReading readPosition()
{
    static uint32_t lastReadTimeMs = 0;
    static ViveHistory frontHistory{};
    static ViveHistory backHistory{};
    static PositionReading readingRaw{};
    static PositionReading readingFiltered{};

    // Between measurement intervals, return the most recent reading.
    const uint32_t currentTimeMs = millis();
    if (currentTimeMs - lastReadTimeMs >= VIVE_MEASUREMENT_INTERVAL_MS) {

        // We will reject readings that do not come from the same sweep,
        // so that things don't become misaligned.
        bool bothAccepted = false;
        if (ROBOT_VIVE_IS_CONNECTED) {
            const bool frontAccepted = readReceiver(viveFront, frontHistory, readingRaw.front);
            const bool backAccepted = readReceiver(viveBack, backHistory, readingRaw.back);
            bothAccepted = frontAccepted && backAccepted;
        }

        // Check freshness after both receivers have been polled.
        const uint32_t nowMs = millis();
        updateFilteredPosition(readingFiltered, readingRaw, bothAccepted, nowMs);
        readingFiltered.lastUpdateMs = nowMs;
        lastReadTimeMs = currentTimeMs;
    }

    return readingFiltered;
}
#endif
