// The braking state machine from src/controllers.py, in C++17.
// It has no dependencies and allocates no memory.
#pragma once

namespace aeb {

enum class Danger { None = 0, Warn = 1, Brake = 2 };
enum class State { Idle = 0, Warning = 1, Braking = 2, Released = 3 };

class BrakeStateMachine {
public:
    static constexpr double kReleaseOpening = 1.0;  // m/s, the gap must grow this fast
    static constexpr double kMaxLost = 0.5;         // s, keep braking this long without a target

    State step(double t, bool visible, Danger danger, double closing, double ego_speed) noexcept {
        if (visible) last_seen_ = t;

        if (state_ == State::Braking) {
            // Hold: only the end of the danger releases the brake, not a lower danger level.
            const bool opening = visible && closing <= -kReleaseOpening;
            const bool lost = t - last_seen_ >= kMaxLost - 1e-9;
            if (opening || lost || ego_speed <= 0.0) state_ = State::Released;
        } else if (visible && danger == Danger::Brake) {
            state_ = State::Braking;
        } else if (visible && danger == Danger::Warn) {
            state_ = State::Warning;
        } else {
            state_ = State::Idle;
        }
        return state_;
    }

    State state() const noexcept { return state_; }

private:
    State state_ = State::Idle;
    double last_seen_ = 0.0;
};

}  // namespace aeb
