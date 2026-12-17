/**
 * @file MotionReference.hpp
 * @brief Declarations of the knot-based motion reference of the MpcReferenceNode path: knot times, yaw and planar
 *        motion extrapolation, posture blending, gravity-compensating forces and the mode schedule from sampled
 *        contact flags.
 *
 * Note: this path is not wired into the running controller; the live reference path is ReferenceManager.
 */

#pragma once
#include <vector>

#include <Eigen/Dense>

#include "terrain_aware_legged_mpc/ReferenceTypes.hpp"

//MARK: This entire file contains only deprecated unused functions. Need to reorganize the contents of these, such as moving rotations/conversions to their own file.
namespace terrain_aware_legged_mpc
{

    /**
     * Compute the knot times of the reference: uniform spacing no larger than the time step, ending exactly at the horizon.
     *
     * @param startTime  Time of the first knot (the estimate time), s.
     * @param horizon    Length of the reference, s, positive.
     * @param timeStep   Largest spacing between knots, s, positive.
     * @return           N + 1 knot times, s, with N = max( 1, ceil( horizon / timeStep - 1e-9 ) ); the 1e-9 keeps
     *                   a ratio that rounding lifts just above an integer from adding a knot.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    std::vector<double> computeKnotTimes( double startTime,
                                          double horizon,
                                          double timeStep ); // MARK: Why knot times? 

    /**
     * Compute the ZYX Euler angles of an orientation quaternion.
     *
     * @param orientation  Base orientation, body to world, unit quaternion.
     * @return             (yaw, pitch, roll), rad; yaw and roll in (-pi, pi], pitch in [-pi/2, pi/2].
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Vector3d computeEulerZyxFromQuaternion( const Eigen::Quaterniond & orientation ); //MARK : Move to FrameRotations.hpp

    /**
     * Compute the orientation quaternion of ZYX Euler angles.
     *
     * @param eulerZyx  (yaw, pitch, roll), rad.
     * @return          Orientation, body to world, unit quaternion: R = R_z( yaw ) R_y( pitch ) R_x( roll ).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Quaterniond computeQuaternionFromEulerZyx( const Eigen::Vector3d & eulerZyx ); //MARK : Move to FrameRotations.hpp

    /**
     * Compute the yaw angle closest to the previous yaw, so that the yaw stays continuous across +-pi.
     *
     * @param previousYaw  Previous unwrapped yaw, rad.
     * @param yaw          New yaw, rad, any branch.
     * @return             New yaw on the branch of the previous yaw, rad, within pi of previousYaw.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    double computeUnwrappedYaw( double previousYaw,
                                double yaw );

    /**
     * Compute the yaw after the commanded yaw rate has acted for some time.
     *
     * @param initialYaw   Yaw of the estimate, rad.
     * @param yawRate      Commanded yaw rate, rad/s.
     * @param elapsedTime  Time since the estimate, s.
     * @return             Reference yaw, rad, unwrapped.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    double computeExtrapolatedYaw( double initialYaw,
                                   double yawRate,
                                   double elapsedTime );

    /**
     * Compute the world-frame planar velocity of a heading-frame velocity.
     *
     * @param yaw             Heading, rad.
     * @param planarVelocity  (v_x, v_y) in the heading frame, m/s.
     * @return                (v_x, v_y) in the world frame, m/s.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Vector2d computeWorldPlanarVelocity( double                  yaw,
                                                const Eigen::Vector2d & planarVelocity );

    /**
     * Compute the world-frame planar displacement of the base after moving with a constant heading-frame velocity and yaw
     * rate (an exact arc; a straight line when the yaw rate is zero).
     *
     * @param initialYaw      Heading at the start, rad.
     * @param planarVelocity  (v_x, v_y) in the heading frame, m/s.
     * @param yawRate         Yaw rate, rad/s.
     * @param elapsedTime     Duration of the motion, s.
     * @return                (dx, dy) in the world frame, m.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Vector2d computePlanarDisplacement( double                  initialYaw,
                                               const Eigen::Vector2d & planarVelocity,
                                               double                  yawRate,
                                               double                  elapsedTime );

    /**
     * Compute the reference height, pitch and roll: a linear blend from the estimate to the nominal values that is complete
     * after the convergence time.
     *
     * @param estimatedPosture  (z, pitch, roll) of the estimate: m, rad, rad.
     * @param nominalPosture    (z, pitch, roll) the base should hold: m, rad, rad.
     * @param elapsedTime       Time since the estimate, s.
     * @param convergenceTime   Time to reach the nominal values, s; zero or less jumps to them at once.
     * @return                  Reference (z, pitch, roll): m, rad, rad.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Vector3d computePostureReference( const Eigen::Vector3d & estimatedPosture,
                                             const Eigen::Vector3d & nominalPosture,
                                             double                  elapsedTime,
                                             double                  convergenceTime );

    /**
     * Compute the contact forces that carry the robot's weight equally on the stance feet.
     *
     * @param contactFlags  Stance flag of each leg, order FL, FR, RL, RR.
     * @param robotMass     Total mass, kg.
     * @param gravity       Gravitational acceleration, m/s^2, positive.
     * @return              Forces (f_FL, f_FR, f_RL, f_RR), world frame, N, shape (12,); zero for swing feet and when no foot is in stance.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    Eigen::Matrix<double, 3 * NUM_LEGS, 1> computeGravityCompensatingForces( const ContactFlags & contactFlags,
                                                                             double               robotMass,
                                                                             double               gravity );

    /**
     * Compute the contact mode number of a contact configuration.
     *
     * @param contactFlags  Stance flag of each leg, order FL, FR, RL, RR.
     * @return              8 c_FL + 4 c_FR + 2 c_RL + c_RR, in 0 to 15 (15 = all stance).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    int computeContactMode( const ContactFlags & contactFlags );

    /**
     * Solve for the time at which the contact mode changes between two times, by bisection.
     *
     * @param contactSchedule  Contact configuration as a function of time; must not be empty.
     * @param timeBefore       Time with the earlier mode, s.
     * @param timeAfter        Later time with a different mode, s.
     * @return                 Switching time, s, within 1e-6 s.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    double solveModeSwitchTime( const ContactScheduleFunction & contactSchedule,
                                double                          timeBefore,
                                double                          timeAfter );

    /**
     * Build the mode schedule over the horizon from the modes at the knots, refining each switch between two knots.
     *
     * @param knotTimes        Knot times, s.
     * @param knotModes        Contact mode at each knot, same length as knotTimes, not empty.
     * @param contactSchedule  Contact configuration as a function of time; may be empty only when knotModes is
     *                         constant (it is called once per mode change).
     * @return                 Switching times and modes; one mode and no events when the mode never changes.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): the MotionReference path is used only by MpcReferenceNode, which is never built, and by unit tests; the live path is ReferenceManager. See CODE_REVIEW.md" )]]
    ModeSchedule buildModeSchedule( const std::vector<double> &     knotTimes,
                                    const std::vector<int> &        knotModes,
                                    const ContactScheduleFunction & contactSchedule );

}
