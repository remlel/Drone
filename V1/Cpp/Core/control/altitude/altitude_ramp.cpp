#include "altitude_ramp.hpp"
#include <algorithm>


// ---| Constructor |---

AltitudeRamp::AltitudeRamp(float target, float climb_rate)
    : target_(target), climb_rate_(climb_rate) {}

// ---| Methods |---

AltitudeReference AltitudeRamp::step_command(float t) const {
    AltitudeReference ref;
    ref.alt_c = std::min(climb_rate_ * t, target_);
    return ref;
}
