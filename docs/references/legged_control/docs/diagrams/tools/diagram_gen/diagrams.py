"""Architecture definitions (components, data objects, directed dependencies,
subsystem membership) and their grid placement for the legged_control diagrams.

Copied from EECE555x_Project_Diagrams/tools/diagram_gen/diagrams.py; the diagram
content describes qiayuanl/legged_control (master, a7f381c), read from the source.
Shared data objects come from datatypes.T; symbols are kept as DataDef.var metadata
(exported to components/DATA_DICTIONARY.md), not displayed."""
from dgen import Diagram
from datatypes import T, DataDef

# adjacent-subsystem (collapsed) names and owners
X = dict(
    hw=('Hardware Interface', 'ros'),
    cmd=('Command Interface', 'lc'),
    se=('State Estimation', 'lc'),
    ocp=('Optimal Control Problem', 'adapt'),
    mpc=('NMPC (SQP-MPC + MRT)', 'lib'),
    wbc=('Whole-Body Control', 'lc'),
    ctrl=('LeggedController Loop', 'lc'),
)


def ext(D, key, col, row, suffix='', h=None, w=None):
    name, owner = X[key]
    return D.ext('x_' + key + (suffix and '_' + str(abs(hash(suffix)) % 997)), name + (('||' + suffix) if suffix else ''),
                 col, row, owner, h=h, w=w)


def dat(D, id, col, row, name, sub=None, var=None, status='verified', extra=None, w=None, h=None, math=None, **kw):
    """Inline data object: name, type line and (where a convention exists) notation line."""
    return D.d(id, DataDef(id, name, sub=sub, var=var, status=status, math=math, **kw), col, row,
               w=w, h=h, extra=extra)


# =====================================================================
def highlevel():
    """High-level architecture. Rows (pixel centrelines): command interface (top), the
    estimation -> NMPC -> WBC -> joint command chain (middle), OCP / model setup (bottom)."""
    D = Diagram('lc-highlevel', 'legged_control — High-Level Architecture (ROS 1, ros_control plugin)', rowh=1, y0=0)
    D.colgap = {2: 80}
    # ---- column 0: entry points; column 1: their immediate output data
    D.n('op', 'Operator||RViz goal, teleop', 0, 85, 'ros', h=120)
    D.d('gaitf', T['gaitf'], 0, 230)
    D.n('hwr', 'read()||UnitreeHW (UDP LowState)\nor LeggedHWSim (Gazebo)', 0, 640, 'ros', h=220)
    D.n('cam', 'Tracking Camera||optional', 0, 880, 'ros')
    D.d('urdf', T['urdf'], 0, 1040)
    D.d('task', T['task'], 0, 1120)
    D.d('ref', T['ref'], 0, 1200)
    dat(D, 'cv', 1, 50, 'Velocity Command', 'geometry_msgs/Twist (/cmd_vel)')
    dat(D, 'goal', 1, 120, 'Pose Goal', 'geometry_msgs/PoseStamped')
    D.d('js', T['js'], 1, 560)
    D.d('imu', T['imu'], 1, 640)
    D.d('ct', T['ct'], 1, 720)
    D.d('eo', T['extodom'], 1, 880)
    D.g('g_hwr', 'Hardware Interface — read', ['hwr', 'js', 'imu', 'ct'], 'ros')
    # ---- top row: command interface (separate ROS nodes)
    D.n('ttp', 'Target Trajectories\nPublisher', 2, 85, 'lc')
    D.n('gcmd', 'Gait Command||ocs2_legged_robot_ros', 2, 230, 'lib')
    D.d('tt', T['tt'], 3, 85)
    D.d('mst', T['mst'], 3, 230)
    D.g('g_cmd', 'Command Interface (separate nodes)', ['ttp', 'gcmd', 'tt', 'mst'], 'lc')
    # ---- middle row: LeggedController::update chain
    D.n('kf', 'Linear Kalman Filter||KalmanFilterEstimate', 2, 680, 'lc', h=160)
    D.d('rbd', T['rbd'], 3, 660)
    D.d('odom', T['odom'], 3, 750)
    D.g('g_se', 'State Estimation (legged_estimation)', ['kf', 'rbd', 'odom'], 'lc')
    D.n('conv', 'RBD → Centroidal||CentroidalModelRbdConversions', 4, 600, 'lib')
    D.d('obs', T['obs'], 5, 600)
    D.n('mpc', 'SQP-MPC Thread||SqpMpc + HPIPM, 100 Hz', 6, 470, 'lib', h=140)
    D.d('pol', T['policy'], 7, 470)
    D.n('mrt', 'MRT Policy Evaluation||MPC_MRT_Interface', 8, 640, 'lib')
    D.d('xu', T['xu'], 9, 610)
    D.d('mode', T['mode'], 9, 690)
    D.g('g_mpc', 'NMPC (OCS2)', ['mpc', 'pol', 'mrt', 'xu', 'mode'], 'lib')
    D.n('wbc', 'Weighted WBC||single QP, qpOASES', 10, 700, 'lc', h=140)
    D.d('tau', T['tau'], 11, 700)
    D.g('g_wbc', 'Whole-Body Control (legged_wbc)', ['wbc', 'tau'], 'lc')
    D.n('jcmd', 'Joint Command Assembly||$K_p = 0$, $K_d = 3$', 12, 620, 'lc', h=120)
    D.n('safe', 'Safety Checker||roll outside ±90° → stopRequest', 12, 800, 'lc')
    D.d('hyb', T['hyb'], 13, 620)
    # ---- bottom row: OCP and model setup (LeggedController::init)
    D.n('li', 'LeggedInterface||setupOptimalControlProblem', 2, 1120, 'adapt', h=160)
    D.d('ocp', T['ocp'], 3, 1070)
    D.d('pinm', T['pinm'], 3, 1170)
    D.g('g_ocp', 'Optimal Control Problem (legged_interface)', ['li', 'ocp', 'pinm'], 'adapt')
    D.g('g_ctrl', 'LeggedController (legged_controllers: ros_control plugin, 500 Hz update)',
        ['g_se', 'conv', 'obs', 'g_mpc', 'g_wbc', 'jcmd', 'safe', 'hyb', 'g_ocp'], 'lc', pad=20)
    D.n('hww', 'write()||UnitreeHW (UDP LowCmd)\nor LeggedHWSim (PD + ff)', 14, 620, 'ros', h=140)
    D.g('g_hww', 'Hardware Interface — write', ['hww'], 'ros')
    # ---- directed dependencies
    D.e('op', 'cv'); D.e('op', 'goal')
    D.e('hwr', 'js'); D.e('hwr', 'imu'); D.e('hwr', 'ct'); D.e('cam', 'eo')
    D.e('cv', 'ttp'); D.e('goal', 'ttp'); D.e('gaitf', 'gcmd')
    D.e('ttp', 'tt'); D.e('gcmd', 'mst')
    D.e('obs', 'ttp', exit='R', entry='B')
    D.e('js', 'kf'); D.e('imu', 'kf'); D.e('ct', 'kf'); D.e('eo', 'kf')
    D.e('kf', 'rbd'); D.e('kf', 'odom')
    D.e('rbd', 'conv'); D.e('conv', 'obs')
    D.e('tt', 'mpc'); D.e('mst', 'mpc'); D.e('obs', 'mpc', exit='R', entry='L')
    D.e('mpc', 'pol'); D.e('pol', 'mrt', exit='R', entry='T'); D.e('obs', 'mrt')
    D.e('mrt', 'xu'); D.e('mrt', 'mode')
    D.e('xu', 'wbc'); D.e('mode', 'wbc'); D.e('rbd', 'wbc', exit='R', entry='B')
    D.e('wbc', 'tau')
    D.e('xu', 'jcmd'); D.e('tau', 'jcmd')
    D.e('obs', 'safe', exit='R', entry='B')
    D.e('jcmd', 'hyb'); D.e('hyb', 'hww')
    D.e('urdf', 'li'); D.e('task', 'li'); D.e('ref', 'li')
    D.e('li', 'ocp'); D.e('li', 'pinm')
    D.e('ocp', 'mpc', exit='R', entry='B')
    D.e('pinm', 'kf', exit='R', entry='B'); D.e('pinm', 'wbc', exit='R', entry='B')
    D.priority = {('rbd', 'conv'), ('conv', 'obs'), ('mrt', 'xu'), ('xu', 'wbc'), ('wbc', 'tau'),
                  ('tau', 'jcmd'), ('jcmd', 'hyb'), ('hyb', 'hww')}
    return D, 'high_level', 'lc_highlevel'



# =====================================================================
def hardware():
    D = Diagram('lc-hw', '01  Hardware Interface — legged_hw, legged_common, legged_unitree_hw, legged_gazebo', rowh=76)
    D.colgap = {7: 60}
    dat(D, 'cfg', 0, 0, 'Loop Parameters', 'loop_frequency 500, thread_priority 95,\ncycle_time_error_threshold')
    dat(D, 'ls', 0, 1.6, 'LowState', 'Unitree SDK: motorState ×12, imu,\nfootForce ×4 (UDP)')
    dat(D, 'ucfg', 0, 2.9, 'Unitree Parameters', 'contact_threshold 40, power_limit 4')
    D.n('gz', 'Gazebo Physics||joints, base_imu link, ContactManager', 0, 5.2, 'ros', h=100)
    dat(D, 'gcfg', 0, 6.6, 'Simulation Parameters', 'gazebo/delay 0.009, imus,\ncontacts (default.yaml)')
    D.n('loop', 'LeggedHWLoop::update()||read → controllerManager.update → write\nsleep_until next period (SCHED_FIFO)', 1, 0, 'lc', h=80)
    D.n('urd', 'UnitreeHW::read()||copy q, dq, tauEst, IMU\ncontact = footForce > threshold\nreset ff = 0, velDes = 0, kd = 3', 1, 2.2, 'lc', h=100)
    D.n('grd', 'LeggedHWSim::readSim()||velocity by finite difference\nIMU from link pose minus gravity\ncontacts at t − period', 1, 5.6, 'lc', h=100)
    D.g('g_rd', 'read() — one of', ['urd', 'grd'], 'ros')
    dat(D, 'buf', 2, 3.9, 'Raw State Buffers', 'jointData_, imuData_, contactState_\n(arrays the handles point to)')
    D.d('js', T['js'], 3, 2.6)
    D.d('imu', T['imu'], 3, 3.9)
    D.d('ct', T['ct'], 3, 5.2)
    D.g('g_if', 'ros_control Interfaces (legged_common + hardware_interface)', ['buf', 'js', 'imu', 'ct'], 'ros')
    D.ext('x_ctrl', 'LeggedController||update()', 4, 3.9, 'lc', h=200)
    D.d('hyb', T['hyb'], 5, 3.9)
    D.n('uwr', 'UnitreeHW::write()||LowCmd ← q, dq, Kp, Kd, τ\nSafety: PositionLimit, PowerProtect', 6, 2.6, 'lc', h=100)
    D.n('gwr', 'LeggedHWSim::writeSim()||delay buffer, then\n$\\tau = k_p(q_d - q) + k_d(\\dot{q}_d - \\dot{q}) + \\tau_{ff}$', 6, 5.2, 'lc', h=100)
    D.g('g_wr', 'write() — one of', ['uwr', 'gwr'], 'ros')
    dat(D, 'lc', 7, 2.6, 'LowCmd', 'Unitree SDK motorCmd ×12 (UDP)\nmotor PD runs on the drives')
    dat(D, 'eff', 7, 5.2, 'Joint Effort Commands', 'Gazebo joint SetForce (12,)')
    D.e('cfg', 'loop'); D.e('ls', 'urd'); D.e('ucfg', 'urd'); D.e('gz', 'grd'); D.e('gcfg', 'grd')
    D.e('urd', 'buf'); D.e('grd', 'buf')
    D.e('buf', 'js'); D.e('buf', 'imu'); D.e('buf', 'ct')
    D.e('js', 'x_ctrl'); D.e('imu', 'x_ctrl'); D.e('ct', 'x_ctrl')
    D.e('x_ctrl', 'hyb'); D.e('hyb', 'uwr'); D.e('hyb', 'gwr')
    D.e('gcfg', 'gwr', exit='R', entry='B')
    D.e('uwr', 'lc'); D.e('gwr', 'eff')
    return D, 'components/Hardware_Interface', 'lc_01_hardware_interface'


# =====================================================================
def commands():
    D = Diagram('lc-cmd', '02  Command Interface — TargetTrajectoriesPublisher and gait command', rowh=76)
    D.colgap = {6: 60}
    D.ext('x_ctrl', 'LeggedController||observation publisher', 0, 0.0, 'lc')
    dat(D, 'cv', 0, 1.3, 'Velocity Command', 'geometry_msgs/Twist (/cmd_vel)')
    dat(D, 'goal', 0, 2.6, 'Pose Goal', 'geometry_msgs/PoseStamped\n(/move_base_simple/goal)')
    dat(D, 'rcfg', 0, -1.3, 'Reference Parameters', 'comHeight, defaultJointState,\ntarget velocities, mpc.timeHorizon')
    D.d('gaitf', T['gaitf'], 0, 6.0)
    D.n('user', 'Terminal Input||gait name typed by the user', 0, 7.2, 'ros')
    dat(D, 'obs', 1, 0.0, 'Latest Observation', 'ocs2_msgs/mpc_observation')
    D.n('rot', 'Body → World Velocity||$v_W = R(\\psi,\\theta,\\phi)\\, v_B$', 2, 1.3, 'lc')
    D.n('tfl', 'TF Transform to odom||yaw, pitch, roll from quaternion', 2, 2.6, 'ros')
    dat(D, 'vw', 3, 1.3, 'World Velocity Command', 'Vector (3,) + yaw rate')
    dat(D, 'gp', 3, 2.6, 'Goal Pose in odom', 'Vector (6,): x, y, z, yaw, pitch, roll')
    D.n('cvt', 'cmdVelToTargetTrajectories||$p_T = p + v_W T_h$, $\\psi_T = \\psi + \\omega_z T_h$\nvelocity also written into state', 4, 1.3, 'lc', h=80)
    D.n('gtt', 'goalToTargetTrajectories||$T = \\max(|\\Delta\\psi|/\\omega_{max},\\ \\|\\Delta p_{xy}\\|/v_{max})$', 4, 2.6, 'lc', h=80)
    D.d('tt', T['tt'], 5, 1.95, extra='two knots: now, target time')
    D.g('g_ttp', 'TargetTrajectoriesPublisher node (legged_target_trajectories_publisher)',
        ['obs', 'rot', 'tfl', 'vw', 'gp', 'cvt', 'gtt', 'tt'], 'lc')
    D.n('gkp', 'GaitKeyboardPublisher||look up named mode sequence', 2, 6.6, 'lib')
    D.d('mst', T['mst'], 3, 6.6)
    D.g('g_gait', 'legged_robot_gait_command node (ocs2_legged_robot_ros)', ['gkp', 'mst'], 'lib')
    D.ext('x_mpc', 'NMPC||RosReferenceManager', 6, 1.95, 'lib')
    D.ext('x_mpc2', 'NMPC||GaitReceiver', 6, 6.6, 'lib')
    D.e('x_ctrl', 'obs'); D.e('cv', 'rot'); D.e('goal', 'tfl')
    D.e('obs', 'rot', exit='R', entry='T'); D.e('obs', 'cvt', exit='R', entry='T')
    D.e('rot', 'vw'); D.e('tfl', 'gp'); D.e('vw', 'cvt'); D.e('gp', 'gtt')
    D.e('rcfg', 'cvt', exit='R', entry='T'); D.e('rcfg', 'gtt')
    D.e('cvt', 'tt'); D.e('gtt', 'tt'); D.e('tt', 'x_mpc')
    D.e('gaitf', 'gkp'); D.e('user', 'gkp'); D.e('gkp', 'mst'); D.e('mst', 'x_mpc2')
    return D, 'components/Command_Interface', 'lc_02_command_interface'


# =====================================================================
def estimation():
    D = Diagram('lc-se', '03  State Estimation — legged_estimation', rowh=76)
    D.colgap = {9: 60}
    D.ext('x_hw', 'Hardware Interface', 0, 0.8, 'ros', h=180)
    D.ext('x_hw2', 'Hardware Interface', 0, 5.0, 'ros')
    D.ext('x_ocp', 'LeggedInterface||Pinocchio model', 0, 3.0, 'adapt')
    D.n('cam', 'Tracking Camera||optional', 0, 6.4, 'ros')
    D.d('imu', T['imu'], 1, 0.0)
    D.d('js', T['js'], 1, 1.6)
    D.d('ct', T['ct'], 1, 5.0)
    D.d('pinm', T['pinm'], 1, 3.0)
    D.d('eo', T['extodom'], 1, 6.4)
    dat(D, 'kcfg', 1, 7.8, 'Noise Parameters', 'task.info kalmanFilter.*: footRadius,\nprocess / sensor noise')
    D.n('ori', 'updateImu()||ZYX angles from quaternion\n$\\omega_W$ from $\\omega_B$ via ZYX rates', 2, 0.0, 'lc')
    dat(D, 'ang', 3, 0.0, 'Base Orientation & Angular Velocity', 'ZYX angles (3,), world rate (3,)')
    D.g('g_ang', 'Orientation (IMU passthrough, not filtered)', ['ori', 'ang'], 'lc')
    D.n('acc', 'World Acceleration||$a_W = R\\,a_B + g$', 4, 1.9, 'lc')
    dat(D, 'aw', 5, 1.9, 'World Acceleration', 'Vector (3,)', math=r'\mathbf{a}_W \in \mathbb{R}^3')
    D.n('fk', 'Foot Kinematics||pinocchio FK, base at origin,\nbase orientation + joint states', 4, 3.4, 'lib', h=100)
    dat(D, 'fpv', 5, 3.4, 'Base-Relative Feet', 'position, velocity (12,) ×2',
        math=r'\mathbf{p}_s,\ \mathbf{v}_s \in \mathbb{R}^{12}')
    D.n('ns', 'Noise Scaling||swing foot: Q, R blocks ×100', 4, 5.0, 'lc')
    dat(D, 'qr', 5, 5.0, 'Process & Measurement Noise', 'Matrix (18, 18), (28, 28)')
    D.n('rst', 'updateFromTopic()||reset base position and foot states\nfrom external pose (world2odom)', 4, 6.6, 'lc', h=100)
    D.n('kf', 'Predict & Correct||$\\hat{x}^{-} = A\\hat{x} + B a_W$, $P^{-} = APA^{\\top} + Q$\n$y = [p_s; v_s; z_{feet}]$, $S = CP^{-}C^{\\top} + R$\n$\\hat{x} = \\hat{x}^{-} + P^{-}C^{\\top}S^{-1}(y - C\\hat{x}^{-})$', 6, 3.4, 'lc', h=360)
    dat(D, 'xh', 7, 3.4, 'KF State', 'base position, velocity, feet (18,)',
        math=r'\hat{\mathbf{x}} \in \mathbb{R}^{18},\ \mathbf{P} \in \mathbb{R}^{18 \times 18}')
    D.g('g_kf', 'KalmanFilterEstimate::update() (linear KF, legged_control default)',
        ['acc', 'aw', 'fk', 'fpv', 'ns', 'qr', 'rst', 'kf', 'xh'], 'lc', extra=(0, 0, 60, 60))
    D.n('asm', 'Assemble RBD State||updateAngular + updateLinear', 8, 1.2, 'lc')
    D.d('rbd', T['rbd'], 9, 1.2)
    D.n('pub', 'publishMsgs()||throttled to 200 Hz', 8, 4.4, 'lc')
    D.d('odom', T['odom'], 9, 4.4, extra='+ /pose')
    D.n('gt', 'FromTopicStateEstimate||/ground_truth/state (cheater)', 8, 9.6, 'lc')
    D.g('g_alt', 'Alternative: LeggedCheaterController (simulation only)', ['gt'], 'unused')
    D.ext('x_ctrl', 'LeggedController||observation, WBC', 10, 1.2, 'lc')
    D.e('x_hw', 'imu'); D.e('x_hw', 'js'); D.e('x_hw2', 'ct'); D.e('x_ocp', 'pinm'); D.e('cam', 'eo')
    D.e('imu', 'ori'); D.e('ori', 'ang')
    D.e('ang', 'acc'); D.e('imu', 'acc')
    D.e('ang', 'fk'); D.e('js', 'fk'); D.e('pinm', 'fk')
    D.e('ct', 'ns'); D.e('kcfg', 'ns'); D.e('eo', 'rst')
    D.e('acc', 'aw'); D.e('fk', 'fpv'); D.e('ns', 'qr')
    D.e('aw', 'kf'); D.e('fpv', 'kf'); D.e('qr', 'kf'); D.e('rst', 'kf')
    D.e('kf', 'xh'); D.e('xh', 'kf', exit='R', entry='B')
    D.e('xh', 'asm'); D.e('ang', 'asm'); D.e('asm', 'rbd'); D.e('xh', 'pub'); D.e('pub', 'odom')
    D.e('rbd', 'x_ctrl'); D.e('gt', 'rbd', exit='R', entry='B')
    return D, 'components/State_Estimation', 'lc_03_state_estimation'


# =====================================================================
def ocp():
    D = Diagram('lc-ocp', '04  Optimal Control Problem — legged_interface', rowh=76)
    D.colgap = {6: 60, 7: 60}
    D.d('urdf', T['urdf'], 0, 0.5)
    D.d('task', T['task'], 0, 2.6)
    D.d('ref', T['ref'], 0, 5.0)
    D.n('pin', 'createPinocchioInterface||free-flyer + 12 joints', 1, 0.0, 'lib')
    D.n('cmi', 'createCentroidalModelInfo||full centroidal dynamics, 4 contacts', 1, 1.2, 'lib')
    D.d('pinm', T['pinm'], 2, 0.6)
    D.g('g_model', 'setupModel()', ['pin', 'cmi', 'pinm'], 'lib')
    dat(D, 'wts', 2, 2.6, 'Cost & Constraint Settings', 'Q (24,24), R (24,24), μ 0.3, barrier,\ncollision pairs, swing config')
    D.n('gs', 'GaitSchedule||modes over $[t_0 - T, t_f + T]$', 1, 5.0, 'lib')
    dat(D, 'ms', 2, 5.0, 'Mode Schedule', 'event times + stance-leg modes')
    D.n('swp', 'SwingTrajectoryPlanner||cubic spline $z(t)$, apex swingHeight\nterrain height fixed at 0', 3, 5.0, 'adapt', h=80)
    dat(D, 'zr', 4, 5.0, 'Swing Height Reference', 'z, ż per foot and time',
        math=r'z_{ref,i}(t),\ \dot{z}_{ref,i}(t)')
    D.g('g_rm', 'SwitchedModelReferenceManager', ['gs', 'ms', 'swp', 'zr'], 'adapt')
    D.n('hfc', 'Hard Friction Cone||useHardFrictionConeConstraint', 1, 8.6, 'unused')
    D.g('g_alt', 'Alternative (default false)', ['hfc'], 'unused')
    D.n('dyn', 'LeggedRobotDynamicsAD||$\\dot{x} = f(x, u)$ centroidal, CppAD', 5, 0.0, 'lib')
    D.n('cost', 'Base Tracking Cost||$\\|x - x_{ref}\\|_Q^2 + \\|u - u_{wc}\\|_R^2$', 5, 1.1, 'adapt')
    D.n('fc', 'Friction Cone (stance, soft)||$\\mu f_z - \\sqrt{f_x^2 + f_y^2 + \\epsilon} \\geq 0$', 5, 2.2, 'adapt')
    D.n('zf', 'Zero Force (swing)||$f_i = 0$', 5, 3.3, 'adapt')
    D.n('zv', 'Zero Velocity (stance)||$v_{foot,i} = 0$', 5, 4.4, 'adapt')
    D.n('nv', 'Normal Velocity (swing)||$v_{z,i} = \\dot{z}_{ref,i}(t)$', 5, 5.5, 'adapt')
    D.n('sc', 'Self-Collision (soft)||calf / foot pairs ≥ 0.05 m', 5, 6.6, 'adapt')
    D.n('pre', 'LeggedRobotPreComputation||pinocchio kinematics, swing configs', 5, 7.7, 'adapt')
    D.n('ini', 'LeggedRobotInitializer||weight-compensating input', 5, 8.8, 'adapt')
    D.n('rol', 'TimeTriggeredRollout', 5, 9.9, 'lib')
    D.g('g_terms', 'setupOptimalControlProblem(): terms added to the problem', ['dyn', 'cost', 'fc', 'zf', 'zv', 'nv', 'sc', 'pre', 'ini', 'rol'], 'adapt')
    D.d('ocpd', T['ocp'], 6, 4.95, h=800)
    D.g('g_li', 'LeggedInterface', ['g_model', 'g_rm', 'g_alt', 'wts', 'g_terms', 'ocpd'], 'lc', pad=20)
    D.ext('x_mpc', 'NMPC||SqpMpc', 7, 4.95, 'lib')
    D.ext('x_wbc', 'WBC / State Estimation', 7, 0.0, 'lc')
    D.e('urdf', 'pin'); D.e('urdf', 'cmi'); D.e('task', 'cmi', exit='R', entry='B'); D.e('pin', 'pinm'); D.e('cmi', 'pinm')
    D.e('pinm', 'dyn'); D.e('pinm', 'x_wbc', exit='R', entry='B')
    D.e('task', 'wts'); D.e('wts', 'cost'); D.e('wts', 'fc'); D.e('wts', 'sc')
    D.e('ref', 'gs'); D.e('wts', 'swp', exit='R', entry='T')
    D.e('gs', 'ms'); D.e('ms', 'swp'); D.e('swp', 'zr')
    D.e('ms', 'zf'); D.e('ms', 'zv')
    D.e('zr', 'nv'); D.e('zr', 'pre')
    for t in ('dyn', 'cost', 'fc', 'zf', 'zv', 'nv', 'sc', 'pre', 'ini', 'rol'):
        D.e(t, 'ocpd')
    D.e('ocpd', 'x_mpc')
    return D, 'components/Optimal_Control_Problem', 'lc_04_optimal_control_problem'


# =====================================================================
def nmpc():
    D = Diagram('lc-mpc', '05  NMPC — OCS2 SqpMpc and MPC_MRT_Interface inside LeggedController', rowh=76)
    D.ext('x_cmd', 'Command Interface', 0, 0.5, 'lc', h=140)
    D.ext('x_ocp', 'LeggedInterface', 0, 2.6, 'adapt')
    D.ext('x_ctrl', 'LeggedController||update(), 500 Hz', 0, 5.0, 'lc')
    D.d('tt', T['tt'], 1, 0.0)
    D.d('mst', T['mst'], 1, 1.1)
    D.d('ocp', T['ocp'], 1, 2.6)
    D.d('obs', T['obs'], 1, 5.0)
    dat(D, 'scfg', 1, 3.8, 'Solver Settings', 'horizon 1.0 s, dt 0.015, 1 SQP iteration,\nmpcDesiredFrequency 100 Hz')
    D.n('rrm', 'RosReferenceManager||target trajectories', 2, 0.0, 'lib')
    D.n('grc', 'GaitReceiver||insert mode sequence template', 2, 1.1, 'lib')
    D.n('ms', 'Multiple Shooting||$x_{k+1} = x_k + \\Delta t\\, f(x_k, u_k)$ (RK2)', 3, 2.6, 'lib')
    D.n('lq', 'Linear-Quadratic Approximation||CppAD derivatives,\nequality projection', 4, 2.6, 'lib')
    D.n('hp', 'HPIPM QP Solve', 5, 2.6, 'lib')
    D.n('ls', 'Line Search||filter on cost and constraints', 6, 2.6, 'lib')
    dat(D, 'pol', 7, 2.6, 'MPC Policy', 'ocs2 PrimalSolution')
    D.g('g_sqp', 'SqpMpc::run() in the MPC thread (executeAndSleep at 100 Hz)', ['ms', 'lq', 'hp', 'ls', 'pol'], 'lib')
    D.n('buf', 'setCurrentObservation()||thread-safe buffer', 2, 5.0, 'lib')
    D.n('upd', 'updatePolicy()||swap in newest policy', 8, 4.6, 'lib')
    D.n('ev', 'evaluatePolicy($t_{now}$)||interpolate state, input, mode', 9, 4.6, 'lib')
    D.d('xu', T['xu'], 10, 4.2)
    D.d('mode', T['mode'], 10, 5.2)
    D.g('g_mrt', 'MPC_MRT_Interface (controller thread)', ['buf', 'upd', 'ev'], 'lib')
    D.ext('x_wbc', 'WBC and Joint Command', 11, 4.7, 'lc', h=140)
    D.e('x_cmd', 'tt'); D.e('x_cmd', 'mst'); D.e('x_ocp', 'ocp'); D.e('x_ctrl', 'obs')
    D.e('tt', 'rrm'); D.e('mst', 'grc')
    D.e('rrm', 'ms'); D.e('grc', 'ms')
    D.e('ocp', 'ms'); D.e('scfg', 'ms', exit='R', entry='B')
    D.e('obs', 'buf'); D.e('buf', 'ms', exit='R', entry='B')
    D.e('ms', 'lq'); D.e('lq', 'hp'); D.e('hp', 'ls'); D.e('ls', 'pol')
    D.e('pol', 'upd', exit='R', entry='T'); D.e('upd', 'ev'); D.e('obs', 'ev', exit='R', entry='B')
    D.e('ev', 'xu'); D.e('ev', 'mode'); D.e('xu', 'x_wbc'); D.e('mode', 'x_wbc')
    return D, 'components/NMPC', 'lc_05_nmpc'


# =====================================================================
def wbc():
    D = Diagram('lc-wbc', '06  Whole-Body Control — legged_wbc', rowh=76)
    D.colgap = {4: 60, 8: 60}
    D.ext('x_mpc', 'NMPC', 0, 1.0, 'lib', h=140)
    D.ext('x_se', 'State Estimation', 0, 3.4, 'lc')
    D.ext('x_ocp', 'LeggedInterface', 0, 4.8, 'adapt')
    D.d('xu', T['xu'], 1, 0.4)
    D.d('mode', T['mode'], 1, 1.6)
    D.d('rbd', T['rbd'], 1, 3.4)
    D.d('pinm', T['pinm'], 1, 4.8)
    dat(D, 'wcfg', 1, 6.2, 'Task Settings', 'μ 0.3, τ limit 33.5 N·m, swing kp 350 kd 37,\nweights 100 / 1 / 0.01')
    D.n('ud', 'updateDesired()||pinocchio at $x^{*}$, $u^{*}$', 2, 0.4, 'lib')
    D.n('cf', 'Contact Flags||modeNumber2StanceLeg', 2, 1.8, 'lc')
    D.n('um', 'updateMeasured()||crba $M$, nonLinearEffects $h$,\nfoot $J$, $\\dot{J}$', 2, 3.6, 'lib', h=80)
    dat(D, 'dk', 3, 0.4, 'Desired Kinematics', 'foot positions / velocities,\ncentroidal momentum matrix')
    dat(D, 'cs', 3, 1.8, 'Planned Contact Flags', 'Boolean array (4,)')
    dat(D, 'dt', 3, 3.6, 'Measured Dynamics Terms', 'M (18,18), h (18,), J, J̇ (12,18)',
        math=r'\mathbf{M} \in \mathbb{R}^{18 \times 18},\ \mathbf{J} \in \mathbb{R}^{12 \times 18}')
    D.n('t1', 'Floating-Base EoM||$M\\ddot{q} + h = J^{\\top} f + S^{\\top}\\tau$', 4, 0.0, 'lc')
    D.n('t2', 'Torque Limits||$|\\tau| \\leq \\tau_{max}$', 4, 1.1, 'lc')
    D.n('t3', 'Friction Pyramid, Swing Zero Force||$|f_{x,y}| \\leq \\mu f_z$; swing $f = 0$', 4, 2.2, 'lc')
    D.n('t4', 'No Contact Motion (stance)||$J_c\\ddot{q} + \\dot{J}_c\\dot{q} = 0$', 4, 3.3, 'lc')
    D.g('g_con', 'Constraints (hard)', ['t1', 't2', 't3', 't4'], 'lc')
    D.n('t5', 'Swing Leg Task (×100)||$J\\ddot{q} = k_p e_p + k_d e_v - \\dot{J}\\dot{q}$', 4, 5.0, 'lc')
    D.n('t6', 'Base Acceleration Task (×1)||$\\ddot{q}_b = A_b^{-1}(\\dot{h}^{*} - \\dot{A}v - A_j\\ddot{q}_j)$', 4, 6.1, 'lc')
    D.n('t7', 'Contact Force Task (×0.01)||$f = f^{*}$', 4, 7.2, 'lc')
    D.g('g_wt', 'Weighted Tasks (cost)', ['t5', 't6', 't7'], 'lc')
    D.n('asm', 'QP Assembly||$z = [\\ddot{q}; f; \\tau]$\n$H = A^{\\top}A$, $g = -A^{\\top}b$', 5, 3.6, 'lc', h=640)
    D.n('qp', 'qpOASES QProblem||new problem each tick, nWSR 20', 6, 3.6, 'lib')
    D.d('z', T['wsol'], 7, 3.6)
    D.n('tx', 'Torque Extraction||$\\tau = z_{30:42}$', 8, 3.6, 'lc')
    D.d('tau', T['tau'], 9, 3.6)
    D.n('hwbc', 'HierarchicalWbc + HoQp||3 priority levels, null-space QPs', 6, 6.6, 'unused')
    D.g('g_alt', 'Alternative (not used by LeggedController)', ['hwbc'], 'unused')
    D.g('g_w', 'WeightedWbc::update() (LeggedController default)',
        ['xu', 'mode', 'rbd', 'pinm', 'wcfg', 'ud', 'cf', 'um', 'dk', 'cs', 'dt', 'g_con', 'g_wt', 'asm', 'qp', 'z', 'tx', 'tau', 'g_alt'], 'lc', pad=20)
    D.ext('x_jc', 'Joint Command Assembly', 10, 3.6, 'lc')
    D.e('x_mpc', 'xu'); D.e('x_mpc', 'mode'); D.e('x_se', 'rbd'); D.e('x_ocp', 'pinm')
    D.e('xu', 'ud'); D.e('mode', 'cf'); D.e('rbd', 'um'); D.e('pinm', 'um')
    D.e('ud', 'dk'); D.e('cf', 'cs'); D.e('um', 'dt')
    D.e('dt', 't1'); D.e('cs', 't3'); D.e('dt', 't4'); D.e('cs', 't4')
    D.e('dk', 't5'); D.e('dk', 't6'); D.e('xu', 't7')
    D.e('wcfg', 't2')
    for t in ('t1', 't2', 't3', 't4', 't5', 't6', 't7'):
        D.e(t, 'asm')
    D.e('asm', 'qp'); D.e('qp', 'z'); D.e('z', 'tx'); D.e('tx', 'tau'); D.e('tau', 'x_jc')
    return D, 'components/Whole_Body_Control', 'lc_06_whole_body_control'


# =====================================================================
def controller():
    D = Diagram('lc-ctrl', '07  LeggedController::update() — legged_controllers', rowh=76)
    D.colgap = {12: 60}
    D.ext('x_hw', 'Hardware Interface||read()', 0, 1.0, 'ros', h=200)
    D.d('js', T['js'], 1, 0.0)
    D.d('imu', T['imu'], 1, 1.1)
    D.d('ct', T['ct'], 1, 2.2)
    D.n('se', 'updateStateEstimation()||stateEstimate_->update()', 2, 1.1, 'lc', h=200)
    D.d('rbd', T['rbd'], 3, 1.1)
    D.n('conv', 'computeCentroidalStateFromRbdModel||yaw unwrapped with\nshortest_angular_distance', 4, 1.1, 'lib', h=80)
    D.d('obs', T['obs'], 5, 1.1)
    D.n('mrt', 'MPC_MRT_Interface||setCurrentObservation, updatePolicy,\nevaluatePolicy', 6, 1.1, 'lib', h=100)
    D.d('xu', T['xu'], 7, 0.5)
    D.d('mode', T['mode'], 7, 1.7)
    D.n('ref', 'Joint References||$q_d$ = getJointAngles($x^{*}$)\n$\\dot{q}_d$ = getJointVelocities($u^{*}$)', 8, 0.0, 'lc', h=80)
    D.n('wbc', 'wbc_->update()||WeightedWbc', 8, 1.7, 'lc')
    dat(D, 'qd', 9, 0.0, 'Desired Joint Position & Velocity', 'Vector (12,) ×2')
    D.d('tau', T['tau'], 9, 1.7)
    D.n('cmd', 'setCommand||$(q_d, \\dot{q}_d, K_p = 0, K_d = 3, \\tau)$', 10, 0.8, 'lc', h=100)
    D.d('hyb', T['hyb'], 11, 0.8)
    D.n('safe', 'SafetyChecker::check||roll outside ±π/2', 6, 3.6, 'lc')
    D.n('stop', 'stopRequest()||controller manager stops controller', 7, 3.6, 'ros')
    D.n('vis', 'Visualization & Publishing||LeggedRobotVisualizer, self-collision', 6, 4.9, 'lib')
    dat(D, 'om', 7, 4.9, 'Observation Message', 'ocs2_msgs/mpc_observation')
    D.g('g_upd', 'LeggedController::update(time, period), 500 Hz',
        ['js', 'imu', 'ct', 'se', 'rbd', 'conv', 'obs', 'mrt', 'xu', 'mode', 'ref', 'wbc', 'qd', 'tau', 'cmd', 'hyb', 'safe', 'stop', 'vis', 'om'], 'lc', pad=20)
    D.ext('x_hw2', 'Hardware Interface||write()', 12, 0.8, 'ros')
    D.ext('x_cmd', 'Command Interface', 12, 4.9, 'lc')
    D.e('x_hw', 'js'); D.e('x_hw', 'imu'); D.e('x_hw', 'ct')
    D.e('js', 'se'); D.e('imu', 'se'); D.e('ct', 'se')
    D.e('se', 'rbd'); D.e('rbd', 'conv'); D.e('conv', 'obs'); D.e('obs', 'mrt')
    D.e('mrt', 'xu'); D.e('mrt', 'mode')
    D.e('xu', 'ref'); D.e('ref', 'qd'); D.e('xu', 'wbc'); D.e('mode', 'wbc'); D.e('rbd', 'wbc', exit='R', entry='B')
    D.e('wbc', 'tau'); D.e('qd', 'cmd'); D.e('tau', 'cmd'); D.e('cmd', 'hyb'); D.e('hyb', 'x_hw2')
    D.e('obs', 'safe', exit='R', entry='L'); D.e('safe', 'stop'); D.e('obs', 'vis', exit='R', entry='L'); D.e('vis', 'om'); D.e('om', 'x_cmd')
    return D, 'components/Controller_Loop', 'lc_07_controller_loop'


# =====================================================================
ALL = [
    ('hl', highlevel),
    ('hw', hardware), ('cmd', commands), ('se', estimation), ('ocp', ocp),
    ('mpc', nmpc), ('wbc', wbc), ('ctrl', controller),
]
