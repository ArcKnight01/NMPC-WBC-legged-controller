#pragma once
#include <optional>
#include <Eigen/Dense>


namespace locomotion_reference
{

    /**
     * A ROS-free, axis-aligned height map in the world (odom) frame.
     *
     * Cell ( i, j ) has its centre at
     *     x = origin.x() + i * resolution
     *     y = origin.y() + j * resolution
     * so row index i grows with +x and column index j grows with +y.
     * Unknown cells hold NaN in every layer.
     *
     * The controller fills it from the elevation map (grid_map_msgs/GridMap); converting
     * grid_map's own index convention into this one is the caller's job.
     */
    class TerrainMap
    {
        public:
            /**
             * Build an empty map: every query returns std::nullopt.
             */
            TerrainMap();


            /**
             * Build a map from its layers.
             *
             * @param origin          World position of the centre of cell ( 0, 0 ), m.
             * @param resolution      Cell size, m.
             * @param elevation       Terrain height per cell, m, world z. NaN where unknown.
             * @param variance        Height variance per cell, m^2. NaN where unknown. May be empty (0x0).
             * @param traversability  Traversability per cell in [0, 1], 1 = easy. NaN where unknown. May be empty (0x0).
             */
            TerrainMap( const Eigen::Vector2d & origin,
                        double                  resolution,
                        const Eigen::MatrixXf & elevation,
                        const Eigen::MatrixXf & variance,
                        const Eigen::MatrixXf & traversability );


            /**
             * Determine whether the map holds no cells.
             *
             * @return True when the elevation layer is empty.
             */
            bool isEmpty() const;


            /**
             * Determine whether a position lies inside the map: within half a cell of the outermost cell centres.
             *
             * @param position  World x, y, m.
             * @return          True when the position lies inside the map.
             */
            bool isInside( const Eigen::Vector2d & position ) const;


            /**
             * Compute the terrain height at a position: bilinear interpolation of the four surrounding valid cells;
             * falls back to the nearest valid cell within one cell when some neighbours are NaN.
             *
             * @param position  World x, y, m.
             * @return          Height, m, or std::nullopt when outside the map or no valid cell is near.
             */
            std::optional<double> computeElevation( const Eigen::Vector2d & position ) const;


            /**
             * Get the raw height of the cell containing a position.
             *
             * @param position  World x, y, m.
             * @return          Height, m, or std::nullopt when outside the map or the cell has no finite height.
             */
            std::optional<double> getRawElevation( const Eigen::Vector2d & position ) const;


            /**
             * Get the height variance of the cell containing a position.
             *
             * @param position  World x, y, m.
             * @return          Variance, m^2, or std::nullopt (outside, NaN, or no layer).
             */
            std::optional<double> getVariance( const Eigen::Vector2d & position ) const;


            /**
             * Get the traversability of the cell containing a position.
             *
             * @param position  World x, y, m.
             * @return          Traversability in [0, 1], or std::nullopt (outside, NaN, or no layer).
             */
            std::optional<double> getTraversability( const Eigen::Vector2d & position ) const;


            /**
             * Compute the height spread ( maximum - minimum of the valid cells ) within a radius: large near step edges.
             *
             * @param position  World x, y, m.
             * @param radius    Neighbourhood radius, m.
             * @return          Spread, m, or std::nullopt when no valid cell lies within the radius.
             */
            std::optional<double> computeElevationSpread( const Eigen::Vector2d & position, double radius ) const;


            /**
             * Compute the highest valid terrain point along a straight horizontal segment, sampled every half cell.
             *
             * @param start  Start of the segment, world x, y, m.
             * @param end    End of the segment, world x, y, m.
             * @return       Maximum height, m, or std::nullopt when no sample is valid.
             */
            std::optional<double> computeMaximumElevationAlongSegment( const Eigen::Vector2d & start,
                                                                        const Eigen::Vector2d & end ) const;


            /**
             * Compute the unit terrain surface normal at a position from central differences of computeElevation one
             * cell to either side in x and in y; an axis whose sample on one side is unknown uses the one-sided
             * difference to the height at the position.
             *
             * @param position  World x, y, m.
             * @return          Unit normal, world frame, +z up, or std::nullopt when no slope can be formed along x or y.
             */
            std::optional<Eigen::Vector3d> computeSurfaceNormal( const Eigen::Vector2d & position ) const;


            /**
             * Get the cell size.
             *
             * @return Cell size, m.
             */
            double getResolution() const;


            /**
             * Get the map origin.
             *
             * @return World position of the centre of cell ( 0, 0 ), m.
             */
            Eigen::Vector2d getOrigin() const;


            /**
             * Get the number of rows.
             *
             * @return Number of rows (cells along world x).
             */
            int getRows() const;


            /**
             * Get the number of columns.
             *
             * @return Number of columns (cells along world y).
             */
            int getColumns() const;

        private:
            Eigen::Vector2d origin;
            double          resolution;
            Eigen::MatrixXf elevation;
            Eigen::MatrixXf variance;
            Eigen::MatrixXf traversability;
    };
}
