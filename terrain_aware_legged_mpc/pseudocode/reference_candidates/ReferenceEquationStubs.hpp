#pragma once

// terrain_aware_legged_mpc: inert reference equation signatures for future review.
// Do not add this file to a target, install it, or enable the disabled code.
// Domain aliases below are placeholders; use existing package types if adopted.
// Follow the adjacent README.md for sources, mathematical domains and placement.

#if 0
namespace terrain_aware_legged_mpc::reference_candidates
{

    /**
     * @brief Check centroidal momentum reconstruction.
     * Equation: eq:mpc-centroidal-reconstruction-residual; process: ref_mpc_centroidal_reconstruction_residual.
     * Companion: README.md#eq:mpc-centroidal-reconstruction-residual.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // multiply both map blocks by the matching rate
    // sum
    // subtract target in the same momentum convention


    Vector6 computeCentroidalMomentumReconstructionResidual( const Matrix6 & baseMap, const Matrix6x12 & jointMap, const Vector6 & baseRate, const Vector12 & jointRate, const Vector6 & target );


    /**
     * @brief Check local quadratic predicted reduction.
     * Equation: eq:mpc-predicted-objective-reduction; process: ref_mpc_predicted_objective_reduction.
     * Companion: README.md#eq:mpc-predicted-objective-reduction.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // validate common order and dimensions
    // return minus (gradient dot step + one half step^T hessian step)


    double computePredictedQuadraticCostReduction( const Vector & gradient, const Matrix & hessian, const Vector & step );


}  // namespace terrain_aware_legged_mpc::reference_candidates
#endif
