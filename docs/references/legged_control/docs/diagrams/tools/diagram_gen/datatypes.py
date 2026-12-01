"""Data-object definitions for the legged_control diagrams, decoupled from displayed labels.

Copied from EECE555x_Project_Diagrams/tools/diagram_gen/datatypes.py (DataDef unchanged);
the T table below describes the data that flows through qiayuanl/legged_control
(master, a7f381c). Only the display name and the type subtitle are rendered; symbols
are preserved here and exported to components/DATA_DICTIONARY.md.

Status values
    verified  - established by the legged_control / OCS2 source
    derived   - fixed by the model definition (quadruped: 12 actuated joints, free-flyer base, nv = 18)
    proposed  - not used here
    tbd       - type or dimension unresolved

Evidence paths are relative to src/reference/legged_control unless stated.
"""


class DataDef:
    def __init__(s, key, name, sub=None, var=None, status='tbd', ros=None, native=None,
                 shape=None, evidence=None, note=None, math=None):
        s.key, s.name, s.var, s.status = key, name, var, status
        s.math = math        # robotics notation 'symbol \\in space' (LaTeX), shown as the third line
        s.ros, s.native, s.shape, s.evidence, s.note = ros, native, shape, evidence, note
        if sub is None:
            if ros:
                sub = ros
            elif native and shape:
                sub = f'{native} {shape}'
            elif native:
                sub = native
        s.sub = sub

    def label(s, extra=None, math=None):
        """name || type line(s) [+ qualifier] [+ $math$]. A qualifier joins the type line when
        it fits, keeping data boxes to three lines (name, type, notation)."""
        lines = s.sub.split('\n') if s.sub else []
        if extra:
            if len(lines) == 1 and len(lines[0]) + len(extra) <= 44:
                lines[0] = f'{lines[0]}, {extra}'
            else:
                lines.append(extra)
        m = math if math is not None else s.math
        if m:
            lines.append(f'${m}$')
        return s.name + ('||' + '\n'.join(lines) if lines else '')

    def meta(s):
        return dict(key=s.key, name=s.name, var=s.var, status=s.status, ros=s.ros,
                    native=s.native, shape=s.shape, sub=s.sub, evidence=s.evidence, note=s.note,
                    math=s.math)

    def variant(s, key=None, name=None, sub=None, var=None, note=None):
        """Same data type, different display name/qualifier (e.g. frame-specific copy)."""
        d = DataDef(key or s.key, name or s.name, sub if sub is not None else s.sub, var or s.var, s.status,
                    s.ros, s.native, s.shape, s.evidence, note or s.note)
        return d


T = {}


def dd(key, name, **kw):
    T[key] = DataDef(key, name, **kw)
    return T[key]


# ------------------------------------------------------------------ configuration (entry points)
dd('urdf', 'Robot URDF', var='-', status='verified', native='XML, /tmp/legged_control/<robot>.urdf',
   evidence='legged_common/scripts/generate_urdf.sh; load_controller.launch urdfFile')
dd('task', 'task.info', status='verified', native='Boost INFO: OCP, solver, WBC, KF settings',
   evidence='legged_controllers/config/<robot>/task.info')
dd('ref', 'reference.info', status='verified', native='Boost INFO: gait schedule, defaults',
   evidence='legged_controllers/config/<robot>/reference.info')
dd('gaitf', 'gait.info', status='verified', native='Boost INFO: named mode sequences',
   evidence='legged_controllers/config/<robot>/gait.info')

# ------------------------------------------------------------------ hardware state / command
dd('js', 'Joint States', var='q_j, q̇_j', status='verified', native='Vector', shape='(12,) ×2',
   sub='position, velocity (12,) ×2', evidence='HybridJointHandle::getPosition/getVelocity',
   math=r'\mathbf{q}_j,\ \dot{\mathbf{q}}_j \in \mathbb{R}^{12}')
dd('imu', 'IMU Measurements', var='q_IMU, ω_B, a_B', status='verified',
   sub='orientation (4,), angular vel. (3,),\nlinear accel. (3,) + covariances', evidence='ImuSensorHandle "base_imu"')
dd('ct', 'Measured Contact Flags', var='c_meas', status='verified', native='Boolean array', shape='(4,)',
   evidence='ContactSensorHandle::isContact; UnitreeHW footForce > contact_threshold',
   math=r'\mathbf{c}_{\mathrm{meas}} \in \{0, 1\}^4')
dd('hyb', 'Hybrid Joint Commands', var='q_des, q̇_des, K_p, K_d, τ_ff', status='verified',
   sub='per joint: position, velocity,\nkp, kd, feedforward torque', evidence='HybridJointHandle::setCommand')
dd('tau', 'Joint Torques', var='τ', status='verified', native='Vector', shape='(12,)',
   evidence='LeggedController::update: x.tail(12)', math=r'\boldsymbol{\tau} \in \mathbb{R}^{12}')

# ------------------------------------------------------------------ estimation
dd('rbd', 'Measured RBD State', var='x_rbd = [zyx, p, q_j, ω, v, q̇_j]', status='verified', native='Vector',
   shape='(36,)', evidence='StateEstimateBase::rbdState_', math=r'\mathbf{x}_{\mathrm{rbd}} \in \mathbb{R}^{36}')
dd('odom', 'Estimated Odometry', status='verified', ros='nav_msgs/Odometry (/odom)',
   evidence='StateEstimateBase::publishMsgs')
dd('extodom', 'External Odometry', status='verified', ros='nav_msgs/Odometry',
   sub='nav_msgs/Odometry\n/tracking_camera/odom/sample', evidence='KalmanFilterEstimate constructor')

# ------------------------------------------------------------------ MPC interfaces
dd('obs', 'System Observation', var='(t, x, u, mode)', status='verified',
   sub='ocs2 SystemObservation:\ntime, state (24,), input (24,), mode', evidence='LeggedController::currentObservation_')
dd('xc', 'Centroidal State', var='x = [h_com/m, q_b, q_j]', status='verified', native='Vector', shape='(24,)',
   evidence='CentroidalModelInfo::stateDim', math=r'\mathbf{x} \in \mathbb{R}^{24}')
dd('tt', 'Target Trajectories', status='verified', sub='ocs2_msgs/mpc_target_trajectories',
   evidence='TargetTrajectoriesRosPublisher, topic legged_robot_mpc_target')
dd('mst', 'Mode Sequence Template', status='verified', sub='ocs2_msgs/mode_schedule',
   evidence='GaitReceiver, topic legged_robot_mpc_mode_schedule')
dd('ocp', 'Optimal Control Problem', status='verified', native='ocs2 OptimalControlProblem',
   sub='dynamics, cost, constraints,\nprecomputation', evidence='LeggedInterface::problemPtr_')
dd('pinm', 'Pinocchio Model', status='verified', native='PinocchioInterface + CentroidalModelInfo',
   sub='PinocchioInterface,\nCentroidalModelInfo', evidence='LeggedInterface::getPinocchioInterface')
dd('policy', 'MPC Policy', var='x*(t), u*(t)', status='verified', sub='ocs2 PrimalSolution:\nstate / input trajectories + modes',
   evidence='MPC_MRT_Interface::getPolicy')
dd('xu', 'Optimized State & Input', var='x*, u*', status='verified', native='Vector', shape='(24,) ×2',
   evidence='MPC_MRT_Interface::evaluatePolicy', math=r'\mathbf{x}^{*},\ \mathbf{u}^{*} \in \mathbb{R}^{24}')
dd('mode', 'Planned Mode', var='mode', status='verified', native='size_t stance-leg code',
   evidence='evaluatePolicy plannedMode', math=r'\mathbf{c}_{\mathrm{plan}} \in \{0, 1\}^4')
dd('wsol', 'WBC Solution', var='z = [q̈, f, τ]', status='verified', native='Vector', shape='(42,)',
   evidence='WbcBase::numDecisionVars_', math=r'\mathbf{z} \in \mathbb{R}^{42}')

