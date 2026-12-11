#pragma once
#include <stdint.h>

// Measures the period of an oscillating signal from timestamped samples.
//
// How it works:
//   1. It tracks the highest and lowest values seen so far and treats the
//      midpoint between them as the "centre line" of the oscillation.
//   2. Each time the signal rises through the centre line, that moment is
//      recorded. The centre line is used instead of the peaks because the
//      signal moves fastest there, so the timing is sharpest. Peaks are flat
//      and noisy.
//   3. The time between two rising crossings is one period. To reduce noise it
//      averages over the last several cycles:
//          period = (newest crossing - oldest crossing) / number of cycles
//   4. Each crossing time is interpolated between the two samples on either
//      side of the centre line, so it is more precise than the sample spacing.
class PeriodMeter {
public:
    enum : uint8_t { MAX_CYCLES = 16 };         // most cycles that can be averaged

    // minimumSwingCounts: peak-to-peak size (in sensor counts) below which the
    //                     signal counts as "not oscillating"
    // cyclesWanted:       how many cycles to average over (up to MAX_CYCLES)
    PeriodMeter(int16_t minimumSwingCounts = 400, uint8_t cyclesWanted = 8)
        : minimumSwing(minimumSwingCounts),
          cyclesToAverage(cyclesWanted > MAX_CYCLES ? MAX_CYCLES : cyclesWanted) {}

    // Feed in one sample. Returns true when a new averaged period is available.
    bool addSample(int16_t value, uint32_t timeUs)
    {
        float sample = value;

        if (!hasFirstSample)
        {
            highestValue = lowestValue = previousValue = sample;
            previousTimeUs = timeUs;
            hasFirstSample = true;
            return false;
        }

        // Update the highest and lowest values seen, and the centre line between them.
        if (sample > highestValue) highestValue = sample;
        if (sample < lowestValue)  lowestValue  = sample;
        float centreLine = 0.5f * (highestValue + lowestValue);
        float swing      = highestValue - lowestValue;

        // Let the highest and lowest values slowly drift back toward the centre
        // (time constant about 5 s) so the centre line follows a decaying
        // oscillation. Based on elapsed time, so it works at any sample rate.
        float secondsSinceLastSample = (uint32_t)(timeUs - previousTimeUs) * 1e-6f;
        float shrinkFraction = secondsSinceLastSample * 0.2f;
        if (shrinkFraction > 0.5f) shrinkFraction = 0.5f;
        highestValue -= (highestValue - centreLine) * shrinkFraction;
        lowestValue  += (centreLine - lowestValue)  * shrinkFraction;

        bool newPeriodAvailable = false;

        if (swing < minimumSwing)
        {
            // Nothing is moving: forget the crossings collected so far.
            belowCentreLine = false;
            crossingCount = 0;
        }
        else
        {
            // Note when the signal has dipped well below the centre line. Requiring
            // this before counting a rising crossing stops noise wobbling around
            // the centre line from being counted twice.
            if (sample < centreLine - 0.15f * swing) belowCentreLine = true;

            bool risingThroughCentre = previousValue < centreLine && sample >= centreLine;
            if (belowCentreLine && risingThroughCentre)
            {
                // Estimate when the line was crossed by interpolating between
                // the previous sample and this one.
                float fractionOfInterval = (centreLine - previousValue) / (sample - previousValue);
                uint32_t intervalUs = timeUs - previousTimeUs;
                uint32_t crossingTimeUs = previousTimeUs + (uint32_t)(fractionOfInterval * (float)intervalUs);

                belowCentreLine = false;
                storeCrossing(crossingTimeUs);
                newPeriodAvailable = (crossingCount >= 2);
            }
        }

        previousValue  = sample;
        previousTimeUs = timeUs;
        return newPeriodAvailable;
    }

    float   periodSeconds() const { return latestPeriodSeconds; }
    uint8_t cyclesTimed()   const { return crossingCount ? crossingCount - 1 : 0; }

private:
    void storeCrossing(uint32_t crossingTimeUs)
    {
        if (crossingCount == cyclesToAverage + 1)       // buffer full: drop the oldest crossing
        {
            for (uint8_t i = 1; i < crossingCount; i++) crossingTimesUs[i - 1] = crossingTimesUs[i];
            crossingCount--;
        }
        crossingTimesUs[crossingCount++] = crossingTimeUs;

        if (crossingCount >= 2)
        {
            uint32_t spanUs = crossingTimesUs[crossingCount - 1] - crossingTimesUs[0];
            latestPeriodSeconds = spanUs / 1e6f / (crossingCount - 1);
        }
    }

    int16_t  minimumSwing;
    uint8_t  cyclesToAverage;

    uint32_t crossingTimesUs[MAX_CYCLES + 1] = {};      // times of the most recent rising crossings
    uint8_t  crossingCount = 0;
    float    latestPeriodSeconds = 0;

    float    highestValue = 0;                          // extremes seen, drifting back toward the centre
    float    lowestValue = 0;
    float    previousValue = 0;
    uint32_t previousTimeUs = 0;
    bool     belowCentreLine = false;
    bool     hasFirstSample = false;
};
