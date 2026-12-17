// TODO: Needs to be implemented properly, this struct will contain configurable design related options
namespace terrain_aware_legged_mpc {

    /* 
    Contains the configurable design options for the MPC implementation
    */
    struct MpcDesignOptions {
            // implementation choices, set once in the constructor (REVIEW: one place to swap OCS2 and building blocks)
            /// Implementation of the observation: OCS2 conversion or building blocks.
            // Implementation     observationImplementation;

            /// Source of the terrain plane under the robot.
            // TerrainSource      terrainSource; // TODO: Make the comment contain the different options.

    }
}