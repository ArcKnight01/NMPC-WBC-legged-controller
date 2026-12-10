#pragma once

// state_estimation: inert reference equation signatures for future review.
// Do not add this file to a target, install it, or enable the disabled code.
// Domain aliases below are placeholders; use existing package types if adopted.
// Follow the adjacent README.md for sources, mathematical domains and placement.

#if 0
namespace state_estimation::reference_candidates
{

    /**
     * @brief Score a measurement innovation.
     * Equation: eq:se-normalized-innovation; process: ref_se_normalized_innovation.
     * Companion: README.md#eq:se-normalized-innovation.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // validate dimensions and positive-definite covariance
    // solve S y = innovation
    // return innovation dot y


    double computeNormalizedInnovationSquared( const Vector & innovation, const Matrix & innovationCovariance );


    /**
     * @brief Compare random-walk covariance growth across rates.
     * Equation: eq:se-bias-increment; process: ref_se_bias_increment.
     * Companion: README.md#eq:se-bias-increment.
     * Inputs, output units and validity: see companion.
     */


    // pseudo-code:
    // validate PSD density and nonnegative elapsed time
    // return spectralDensity * dt for the isolated bias block


    Matrix3 computeBiasRandomWalkIncrement( const Matrix3 & spectralDensity, double dt );


}  // namespace state_estimation::reference_candidates
#endif
