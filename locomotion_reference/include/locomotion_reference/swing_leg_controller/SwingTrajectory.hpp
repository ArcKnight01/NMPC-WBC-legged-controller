#pragma once
#include <Eigen/Dense>


namespace locomotion_reference
{

    /**
     * Represents the desired foot motion at one instant of the swing, in the same frame as the start and end positions.
     *
     * @see design.md
     * @see ../../../pseudocode/SwingTrajectory.md
     */
    struct FootReference
    {

        /// Desired foot position, m.
        Eigen::Vector3d position;

        /// Desired foot velocity, m/s.
        Eigen::Vector3d velocity;

        /// Desired foot acceleration, m/s^2.
        Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    };


    /**
     * Implements the swing foot curve: a smooth blend along the straight line from lift-off to touchdown, raised by a
     * bump that reaches the swing height at mid-swing.
     *
     * Holds only the default swing height; every call is a pure function of its arguments. ROS-free.
     *
     * @see design.md
     * @see ../../../pseudocode/SwingTrajectory.md
     */
    class SwingTrajectory
    {
        public:

            /**
             * Store the swing height.
             *
             * @param swingHeight  How far the foot rises above the straight line from start to end, at mid-swing, m.
             */
            SwingTrajectory( double swingHeight );

            /**
             * Compute the desired foot position, velocity and acceleration at one instant of the swing.
             *
             * @param startPosition  Foot position at lift-off, shape (3), m. Any frame, the same as endPosition.
             * @param endPosition    Foot position at touchdown, shape (3), m. Any frame, the same as startPosition.
             * @param swingTime      Time since lift-off, s.
             * @param swingDuration  Time the whole swing takes, s.
             * @return               Desired foot position (m), velocity (m/s) and acceleration (m/s^2), in the frame of the inputs.
             */
            FootReference computeFootReference( const Eigen::Vector3d & startPosition,
                                                const Eigen::Vector3d & endPosition,
                                                double                  swingTime,
                                                double                  swingDuration ) const;

            /**
             * Compute the desired foot position, velocity and acceleration at one instant of the swing, with a given apex height
             * instead of the stored one (for example a terrain-aware height from computeSwingApexHeight).
             *
             * @param startPosition  Foot position at lift-off, shape (3), m. Any frame, the same as endPosition.
             * @param endPosition    Foot position at touchdown, shape (3), m. Any frame, the same as startPosition.
             * @param swingTime      Time since lift-off, s.
             * @param swingDuration  Time the whole swing takes, s.
             * @param swingHeight    How far the foot rises above the straight line from start to end, at mid-swing, m.
             * @return               Desired foot position (m), velocity (m/s) and acceleration (m/s^2), in the frame of the inputs.
             */
            FootReference computeFootReference( const Eigen::Vector3d & startPosition,
                                                const Eigen::Vector3d & endPosition,
                                                double                  swingTime,
                                                double                  swingDuration,
                                                double                  swingHeight ) const;

        private:

            /// Default apex height: how far the foot rises above the straight start-to-end line at mid-swing, m.
            double swingHeight;
    };


    /**
     * Compute how long the swing trajectory takes: swing_time_fraction of the time from lift-off to the next touchdown,
     * so the foot reaches the foothold early and holds it, and at least one control period, so the swing progress
     * swingTime / swingDuration stays finite.
     *
     * @param liftOffTime        Time of lift-off, s (ROS time).
     * @param touchdownTime      Time of the next touchdown, s (ROS time).
     * @param swingTimeFraction  Fraction of the time between lift-off and touchdown the trajectory takes, in (0, 1].
     * @param minimumDuration    Lower limit of the result, s (the control period).
     * @return                   Swing duration, s.
     */
    double computeSwingDuration( double liftOffTime,
                                 double touchdownTime,
                                 double swingTimeFraction,
                                 double minimumDuration );

    /**
     * Compute the time since lift-off, held at the swing duration once the trajectory has ended.
     *
     * @param t              Current time, s (ROS time).
     * @param liftOffTime    Time of lift-off, s (ROS time).
     * @param swingDuration  Swing duration, s.
     * @return               Swing time min( t - liftOffTime, swingDuration ), s.
     */
    double computeSwingTime( double t,
                             double liftOffTime,
                             double swingDuration );
}
