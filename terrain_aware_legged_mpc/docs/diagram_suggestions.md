# Diagram suggestions for the MPC (REVIEW)

Proposed changes to the MPC diagrams in `EECE555x_Project_Diagrams` (`high level/components/MPC/`), so they match the code of December 5, 2026. **All of this is for review; nothing in the diagrams repository was edited.** That repository holds other people's uncommitted work (`Diagram Description.md`, `config/diagram_annotations.json`, `docs/DIAGRAM_CODE_ANNOTATIONS.md`, and others), so these are suggestions to apply by hand. Each one follows the existing diagram format: same box types, legend colours and dashed adjacent-subsystem boxes.

## 1. "Body" to "Base" where the floating base is meant (REVIEW)

- `References`: **Body Reference Generation** → **Base Reference Generation**. The code, headers and companions say base (`buildBaseReferenceTrajectory`, `BaseReferenceSample`, frame B), and "body" collides with "whole body" (WBC) and "rigid body".
- The same wording in `Locomotion Reference` (**Predict Body & Hips**, **Nominal Body & Hip Prediction**, **NMPC Body Reference**) is another component's; suggested for consistency only, with that component's owner.
- Keep **Rigid-Body State Assembly**, **Rigid-Body Dynamics** and **Whole-Body Control**: there "body" is correct.

## 2. Show both observation paths (REVIEW)

`Observation` → **Centroidal State Conversion** is annotated only with OCS2's `CentroidalModelRbdConversions::computeCentroidalStateFromRbdModel`. Suggested: two parallel paths inside the box, with the selector named.

- Building blocks (core implementation colour): **Generalized Coordinates** q → **Euler-Angle Rates** → **Generalized Velocity** v → **Centroidal Momentum Matrix** A_G(q) → **Centroidal Momentum** h_G = A_G v → **Normalize** h_G/m → **Unwrap Yaw** → **Stack State**. Annotation `buildCentroidalState` (CentroidalObservation companion blocks 1 to 9).
- OCS2 (third-party colour): one box **computeCentroidalStateFromRbdModel**, then the shared **Unwrap Yaw**. Annotation `convertRigidBodyStateToCentroidalState` (block 9a).
- A small note on the box: "selected by `observationImplementation` (MpcNode); default building blocks".

## 3. Mark interchangeable OCP terms (REVIEW)

`Optimal_Control_Problem/subcomponents` (`Prediction_Model`, `Cost`, `Constraints`): each of these terms now has an OCS2 class and a building-block class, chosen per term by `ProblemImplementation`:

- Prediction model: `LeggedRobotDynamicsAD` / `BuildingBlockCentroidalDynamics`.
- Tracking cost: `LeggedRobotStateInputQuadraticCost` / `BuildingBlockTrackingCost`.
- Friction cone: `FrictionConeConstraint` (normal z) / `BuildingBlockFrictionConeConstraint` (terrain normal).
- Zero force, zero velocity, normal velocity: `ZeroForceConstraint`, `ZeroVelocityConstraintCppAd`, `NormalVelocityConstraintCppAd` / the three `BuildingBlock…Constraint` classes.

Suggested: one new legend entry, **interchangeable pair (OCS2 ⇄ building blocks)**, drawn as a box whose label has both names on two lines, and the annotation listing both classes. Fewer boxes than drawing each term twice.

## 4. Terrain plane in Prepare Terrain Parameters (REVIEW)

`References` → **Prepare Terrain Parameters** has no implemented content yet. Suggested contents:

- Inputs: **Support Positions** (FK of the measured joints at each foot's last planned stance) and, for source T2, **FootholdPlan** from the Foothold Planner.
- **Fit Terrain Plane** z = a + b x + c y through the four support points, foot radius subtracted.
- Outputs: terrain height under the reference xy, terrain-aligned pitch and roll, vertical reference velocity → **Construct Target Trajectories**; the plane normal → the friction cone (building-block path) in Contact & Terrain Constraints.
- Note: "source FlatGround / T1 measured stance feet / T2 foothold plan, selected by `terrainSource`; which to keep is open".

## 5. Terrain-aware swing heights in Adapt Swing References (REVIEW)

`References` → **Adapt Swing References**: annotate `TerrainAwareReferenceManager::modifyReferences` and `buildSwingHeightSequences`, with an arrow from **FootholdPlan** and from the support positions, into OCS2's swing planner (third-party colour) and on to the normal-velocity constraint. Note: "selected by `swingHeightSource`; OCS2's flat update( modeSchedule, 0 ) is the alternative".

## 6. Data objects (REVIEW)

- Foothold Planner → MPC: **FootholdPlan** (per leg: position, unit normal, `is_valid`; odom frame) in place of the 12-value footholds array.
- Observation: keep the existing measured-mode input, with a "planned mode until a contact topic exists" note, since `observation.mode` is the planned mode.

## Already consistent

- The shooting defect in `equations_reference/09_mpc/03_sqp_and_hpipm.md` uses OCS2's sign, F(x_k, u_k) − x_(k+1), which the code now matches.

## 7. Expanded child diagrams (REVIEW)

Built, not just suggested: `docs/diagrams/expanded/` has generated child diagrams for each MPC box that hides several OCS2 steps, plus a five-part WBC split. Its README says how to adopt them into the diagrams repository.
