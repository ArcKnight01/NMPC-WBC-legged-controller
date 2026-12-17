#pragma once
#include <optional>
#include <Eigen/Dense>


namespace locomotion_reference
{

    /// How a terrain estimate was obtained (item 10): from the 2 x 2 bilinear block, from the nearest valid cell, or not at all.
    enum class TerrainProvenance
    {

        /// No estimate: outside the map or no valid cell near.
        none,

        /// Bilinear interpolation of a 2 x 2 block whose four heights are valid.
        interpolated,

        /// The nearest valid cell among the containing cell and its 8 neighbours.
        nearest_cell
    };


    /**
     * Represents the height, variance and traversability at one position, all from the same supporting cells
     * (alg:locomotion-query-terrain-estimate).
     *
     * A field is std::nullopt when its layer is missing on the support; every field is empty when provenance is none.
     *
     * @see design.md
     * @see ../../../pseudocode/TerrainMap.md
     */
    struct TerrainEstimate
    {

        /// Terrain height, m, world z.
        std::optional<double> height;

        /// Height variance, m^2: weighted mean of the support variances.
        std::optional<double> variance;

        /// Traversability of the worst supporting cell, in [ 0, 1 ], 1 = easy.
        std::optional<double> traversability;

        /// Which support the estimate came from.
        TerrainProvenance     provenance = TerrainProvenance::none;

        /// True if any positive-weight cell was inferred, false for all measured, empty for unknown provenance.
        std::optional<bool>    hasInferredSupport;
    };


    /**
     * Compute the bilinear weights of the four cells of a 2 x 2 block.
     *
     * Reference: eq:locomotion-bilinear-weights (08.02)
     *
     * @param rowFraction  f_u in [0, 1].
     * @param colFraction  f_v in [0, 1].
     * @return             ( (1-fu)(1-fv), fu(1-fv), (1-fu)fv, fu fv ) for cells ( i, j ), ( i+1, j ), ( i, j+1 ), ( i+1, j+1 ).
     */
    Eigen::Vector4d computeBilinearWeights( double rowFraction, double colFraction );


    /**
     * Compute the variance of a terrain estimate from its support: the weighted mean of the cell variances.
     *
     * Reference: eq:locomotion-support-variance (08.02)
     *
     * @param weights    w_k >= 0, summing to 1.
     * @param variances  P_k, m^2, NaN where missing.
     * @return           sum_k w_k P_k, or std::nullopt when a cell with w_k > 0 has no variance.
     */
    std::optional<double> computeSupportVariance( const Eigen::VectorXd & weights, const Eigen::VectorXd & variances );


    /**
     * Compute the traversability of a terrain estimate from its support: the worst cell that carries weight.
     *
     * Reference: eq:locomotion-support-traversability (08.02)
     *
     * @param weights          w_k >= 0.
     * @param traversabilities tau_k, NaN where missing.
     * @return                 min over w_k > 0 of tau_k, or std::nullopt when such a cell has no score.
     */
    std::optional<double> computeSupportTraversability( const Eigen::VectorXd & weights, const Eigen::VectorXd & traversabilities );


    /**
     * Represents an axis-aligned height map in the world (odom) frame, with optional variance and traversability layers.
     *
     * Immutable after construction; the planner replaces the whole map when a new elevation map arrives. ROS-free.
     * Cell ( i, j ) has its centre at
     *     x = origin.x() + i * resolution
     *     y = origin.y() + j * resolution
     * so row index i grows with +x and column index j grows with +y.
     * Unknown cells hold NaN in every layer.
     *
     * foothold_planner fills it from the elevation map (grid_map_msgs/GridMap) through convertGridMapToTerrainMap, which
     * converts grid_map's own index convention into this one.
     *
     * @see design.md
     * @see ../../../pseudocode/TerrainMap.md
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
             * @param inferred        Optional 0/1 measured/inferred support mask.
             */
            TerrainMap( const Eigen::Vector2d & origin,
                        double                  resolution,
                        const Eigen::MatrixXf & elevation,
                        const Eigen::MatrixXf & variance,
                        const Eigen::MatrixXf & traversability,
                        const Eigen::MatrixXf & inferred = Eigen::MatrixXf() );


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
             * Compute the terrain height at a position: the height of queryTerrainEstimate (bilinear interpolation of the
             * four surrounding valid cells; the nearest valid cell within one cell when some neighbours are NaN).
             *
             * @param position  World x, y, m.
             * @return          Height, m, or std::nullopt when outside the map or no valid cell is near.
             */
            std::optional<double> computeElevation( const Eigen::Vector2d & position ) const;


            /**
             * Query height, variance and traversability at a position from one support (item 10): the 2 x 2 bilinear
             * block when its four heights are valid, else the nearest valid cell among the containing cell and its 8
             * neighbours. computeElevation returns this estimate's height.
             *
             * Reference: alg:locomotion-query-terrain-estimate (08.02)
             *
             * @param position  World x, y, m.
             * @return          The estimate; provenance none (all fields empty) outside the map or with no valid cell near.
             */
            TerrainEstimate queryTerrainEstimate( const Eigen::Vector2d & position ) const;


            /**
             * Get the raw height of the cell containing a position.
             *
             * @param position  World x, y, m.
             * @return          Height, m, or std::nullopt when outside the map or the cell has no finite height.
             */
            std::optional<double> getRawElevation( const Eigen::Vector2d & position, std::optional<bool> * hasInferredSupport = nullptr ) const;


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
            [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )]]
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


            /**
             * Get the layers, so a planner-local copy of the map can be rebuilt with changed cells (alg:lr-foot-ground-prior).
             *
             * @return The elevation (m), variance (m^2), traversability and inference mask layers, as stored (a missing layer is 0 x 0).
             */
            const Eigen::MatrixXf & getElevationLayer() const;
            const Eigen::MatrixXf & getVarianceLayer() const;
            const Eigen::MatrixXf & getTraversabilityLayer() const;
            const Eigen::MatrixXf & getInferredLayer() const;

        private:

            /// World position of the centre of cell ( 0, 0 ), m.
            Eigen::Vector2d origin;

            /// Cell size, m.
            double          resolution;

            /// Terrain height per cell, m, world z; rows along +x, columns along +y; NaN where unknown.
            Eigen::MatrixXf elevation;

            /// Height variance per cell, m^2; NaN where unknown; empty (0 x 0) when the layer is missing.
            Eigen::MatrixXf variance;

            /// Traversability per cell in [ 0, 1 ], 1 = easy; NaN where unknown; empty (0 x 0) when the layer is missing.
            Eigen::MatrixXf traversability;

            /// Optional map provenance: 0 measured, 1 inferred, NaN unknown.
            Eigen::MatrixXf inferred;
    };
}
