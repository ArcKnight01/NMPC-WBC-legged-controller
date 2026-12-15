#pragma once
#include <cstdint>


namespace locomotion_reference
{

    /// Number of legs, in the order FL, FR, RL, RR.
    constexpr int    NUM_LEGS = 4;

    /// Gravitational acceleration, m/s^2.
    constexpr double GRAVITY  = 9.81;

    // Contact masks of the two trot phases: bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. The same values as
    // GaitSchedule::TROT_FL_RR and GaitSchedule::TROT_FR_RL, repeated here so the core needs no message type.
    /// Contact mask of the trot phase with FL and RR in stance.
    constexpr uint8_t TROT_FL_RR_CONTACTS = 0b1001;

    /// Contact mask of the trot phase with FR and RL in stance.
    constexpr uint8_t TROT_FR_RL_CONTACTS = 0b0110;
}
