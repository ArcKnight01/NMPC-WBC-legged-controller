#pragma once

// terrain_aware_legged_wbc: inert reference equation signatures for future review.
// Do not add this file to a target, install it, or enable the disabled code.
// Domain aliases below are placeholders; use existing package types if adopted.
// Follow the adjacent README.md for sources, mathematical domains and placement.

#if 0
namespace terrain_aware_legged_wbc::reference_candidates
{

    /**
     * @brief Compute joint position barrier row margins.
     * Equation: eq:wbc-relative-degree-two-joint-reserve; process: ref_wbc_relative_degree_two_joint_reserve.
     * Companion: README.md#eq:wbc-relative-degree-two-joint-reserve.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // form lower and upper margins using opposite velocity and acceleration signs
    // require each to be nonnegative for the candidate constraints


    BarrierMargins computeJointPositionBarrierMargins( const JointState & state, const JointLimits & limits, double firstRate, double secondRate );


    /**
     * @brief Check both faces of a WBC inequality.
     * Equation: eq:wbc-two-sided-primal-reserve; process: ref_wbc_two_sided_primal_reserve.
     * Companion: README.md#eq:wbc-two-sided-primal-reserve.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // validate finite value and ordered bounds
    // evaluate finite lower and upper faces only
    // return maximum positive violation


    double computeTwoSidedPrimalViolation( double value, double lower, double upper );


}  // namespace terrain_aware_legged_wbc::reference_candidates
#endif
