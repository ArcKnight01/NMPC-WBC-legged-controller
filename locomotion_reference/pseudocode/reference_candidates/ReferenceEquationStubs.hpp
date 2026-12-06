#pragma once

// locomotion_reference: inert reference equation signatures for future review.
// Do not add this file to a target, install it, or enable the disabled code.
// Domain aliases below are placeholders; use existing package types if adopted.
// Follow the adjacent README.md for sources, mathematical domains and placement.

#if 0
namespace locomotion_reference::reference_candidates
{

    /**
     * @brief Report nearest eroded patch edge.
     * Equation: eq:loco-minimum-landing-reserve; process: ref_loco_minimum_landing_reserve.
     * Companion: README.md#eq:loco-minimum-landing-reserve.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // validate region and normalized outward normals
    // evaluate reserve on each edge
    // return minimum
    // negative is outside


    double computeMinimumFootholdEdgeReserve( Vector2 candidate, const Halfspaces2D & edges, double radius, double margin );


    /**
     * @brief Measure terminal position error by axis.
     * Equation: eq:loco-touchdown-frame-error; process: ref_loco_touchdown_frame_error.
     * Companion: README.md#eq:loco-touchdown-frame-error.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // verify proper rotation and same-event point association
    // rotate actual minus target into contact frame
    // split tangent and normal


    TouchdownFrameError computeTouchdownFramePositionError( Vector3 actual, Vector3 target, Matrix3 worldFromContact );


}  // namespace locomotion_reference::reference_candidates
#endif
