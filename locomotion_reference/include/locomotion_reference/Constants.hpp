#pragma once
#include <cstdint>


namespace locomotion_reference
{
    constexpr int    NUM_LEGS = 4;       // FL, FR, RL, RR
    constexpr double GRAVITY  = 9.81;    // Gravitational acceleration (m/s^2)

    // Contact masks of the two trot phases: bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. The same values as
    // GaitSchedule::TROT_FL_RR and GaitSchedule::TROT_FR_RL, repeated here so the core needs no message type
    constexpr uint8_t TROT_FL_RR_CONTACTS = 0b1001;
    constexpr uint8_t TROT_FR_RL_CONTACTS = 0b0110;
}
