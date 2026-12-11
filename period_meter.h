#ifndef H_PERIOD_METER
#define H_PERIOD_METER

#include <stdint.h>

// Feed it timestamped samples of an oscillating signal. It finds the upward
// crossings of the signal's midpoint (tracked from its min and max),
// interpolates between samples for sub-sample timing, and reports the
// period averaged over the last N cycles.
class PeriodMeter {
public:
    static const uint8_t MAX_CYCLES = 16;

    // minSwing: peak-to-peak counts below which nothing is considered moving
    PeriodMeter(int16_t minSwing = 400, uint8_t avgCycles = 8)
        : minSwing_(minSwing),
          avgCycles_(avgCycles > MAX_CYCLES ? MAX_CYCLES : avgCycles) {}

    // Returns true when a new averaged period is available.
    bool update(int16_t z, uint32_t tUs)
    {
        float f = z;
        if (!seen_) { hi_ = lo_ = prevZ_ = f; prevT_ = tUs; seen_ = true; return false; }

        if (f > hi_) hi_ = f;
        if (f < lo_) lo_ = f;
        float mid   = 0.5f * (hi_ + lo_);
        float swing = hi_ - lo_;
        float dt = (uint32_t)(tUs - prevT_) * 1e-6f;
        float k  = dt * 0.2f;                 // ~5 s shrink time constant at any sample rate
        if (k > 0.5f) k = 0.5f;
        hi_ -= (hi_ - mid) * k;               // slow shrink so damping is tracked
        lo_ += (mid - lo_) * k;

        bool fired = false;
        if (swing < minSwing_) {              // nothing moving: reset
            armed_ = false;
            n_ = 0;
        } else {
            if (f < mid - 0.15f * swing) armed_ = true;      // dipped below: ready for a crossing
            if (armed_ && prevZ_ < mid && f >= mid) {
                float frac = (mid - prevZ_) / (f - prevZ_);
                uint32_t cross = prevT_ + (uint32_t)(frac * (float)(uint32_t)(tUs - prevT_));
                armed_ = false;
                push(cross);
                fired = (n_ >= 2);
            }
        }
        prevZ_ = f;
        prevT_ = tUs;
        return fired;
    }

    float   periodSec() const { return period_; }
    uint8_t cycles()    const { return n_ ? n_ - 1 : 0; }

private:
    void push(uint32_t c)
    {
        if (n_ == avgCycles_ + 1) {           // full: drop the oldest crossing
            for (uint8_t i = 1; i < n_; i++) cross_[i - 1] = cross_[i];
            n_--;
        }
        cross_[n_++] = c;
        if (n_ >= 2)
            period_ = (uint32_t)(cross_[n_ - 1] - cross_[0]) / 1e6f / (n_ - 1);
    }

    int16_t  minSwing_;
    uint8_t  avgCycles_;
    uint32_t cross_[MAX_CYCLES + 1] = {};
    uint8_t  n_ = 0;
    float    period_ = 0, hi_ = 0, lo_ = 0, prevZ_ = 0;
    uint32_t prevT_ = 0;
    bool     armed_ = false, seen_ = false;
};

#endif
