#pragma once

// execution_interface: inert reference equation signatures for future review.
// Do not add this file to a target, install it, or enable the disabled code.
// Domain aliases below are placeholders; use existing package types if adopted.
// Follow the adjacent README.md for sources, mathematical domains and placement.

#if 0
namespace execution_interface::reference_candidates
{

    /**
     * @brief Account for downstream effort and clipping.
     * Equation: eq:exec-final-effort-reserve; process: ref_exec_final_effort_reserve.
     * Companion: README.md#eq:exec-final-effort-reserve.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // form requested feedback-inclusive torque
    // compare absolute requested torque with active limit
    // separately report measured or simulated applied effort


    EffortReserve computeFinalEffortReserve( const EffortCommand & command, const JointState & measured, double effortLimit );


}  // namespace execution_interface::reference_candidates
#endif
