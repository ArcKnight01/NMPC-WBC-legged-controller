#pragma once
#include <Eigen/Dense>


namespace swing_leg_controller{

    // Desired foot motion at one instant of the swing, in the same frame as the start and end positions
    struct FootReference{
        Eigen::Vector3d position;                                // Desired foot position (m)
        Eigen::Vector3d velocity;                                // Desired foot velocity (m/s)
        Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // Desired foot acceleration (m/s^2)
    };


    class SwingTrajectory{
        public:
            /**
             * Store the swing height.
             *
             * @param swingHeight  How far the foot rises above the straight line from start to end, at mid-swing, m.
             */
            SwingTrajectory( double swingHeight );

            /**
             * Compute the desired foot position and velocity at one instant of the swing.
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
             * Compute the desired foot position and velocity at one instant of the swing, with a given apex height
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
            double swingHeight;
    };
}
