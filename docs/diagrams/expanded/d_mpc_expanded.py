from dhelp import Diagram, T, c, dat, ext, td

FOLDER = 'high level/components/MPC'


def mpc_obs_cmm():
    D = Diagram('x-cmm', 'Centroidal Momentum Matrix', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_obs', 'Observation', 0, 1.0, '5550')
    ext(D, 'model', 0, 3.0)
    td(D, 'q', 'qgen', 1, 1.0)
    td(D, 'model', 'model', 1, 3.0)
    c(D, 'fk', 'Compute Joint Placements||pinocchio::forwardKinematics()\n$^{0}\\mathbf{M}_i = {}^{0}\\mathbf{M}_{\\lambda(i)}\\,{}^{\\lambda(i)}\\mathbf{M}_i(q_i)$', 2, 1.0, 'lib', impl='running')
    dat(D, 'oMi', 3, 1.0, 'Joint Placements', 'Array (n_J,) of SE(3), world frame', math=r'{}^{0}\mathbf{M}_i \in SE(3)')
    c(D, 'yw', 'Express Body Inertias in World||$^{0}\\mathbf{Y}_i = {}^{0}\\mathbf{M}_i \\cdot \\mathbf{Y}_i$', 4, 0.0, 'lib', impl='running')
    dat(D, 'oY', 5, 0.0, 'World Body Inertias', 'Spatial inertia per body', math=r'{}^{0}\mathbf{Y}_i \in \mathbb{R}^{6 \times 6}')
    c(D, 'jw', 'Express Motion Subspaces in World||$^{0}\\mathbf{S}_i = {}^{0}\\mathbf{M}_i\\,\\mathbf{S}_i$', 4, 2.0, 'lib', impl='running')
    dat(D, 'oS', 5, 2.0, 'World Motion Subspaces', 'Matrix (6, n_vi) per joint', math=r'{}^{0}\mathbf{S}_i \in \mathbb{R}^{6 \times n_{v,i}}')
    D.g('g_fwd', 'Forward Pass (root to leaves)', ['fk', 'oMi', 'yw', 'oY', 'jw', 'oS'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'crb', 'Accumulate Composite Inertias||$\\mathbf{Y}^{c}_{\\lambda(i)} \\leftarrow \\mathbf{Y}^{c}_{\\lambda(i)} + \\mathbf{Y}^{c}_i$', 6, 0.0, 'lib', impl='running')
    dat(D, 'Yc', 7, 0.0, 'Composite Inertias', 'Spatial inertia per subtree', math=r'{}^{0}\mathbf{Y}^{c}_i \in \mathbb{R}^{6 \times 6}')
    c(D, 'ago', 'Map Joint Rates to Momentum at Origin||$\\mathbf{A}_O[:, i] = {}^{0}\\mathbf{Y}^{c}_i\\,{}^{0}\\mathbf{S}_i$', 8, 1.0, 'lib', impl='running')
    dat(D, 'AO', 9, 1.0, 'Momentum Map at World Origin', 'Matrix (6, 18)', math=r'\mathbf{A}_O \in \mathbb{R}^{6 \times 18}')
    D.g('g_bwd', 'Backward Pass (leaves to root)', ['crb', 'Yc', 'ago'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'com', 'Compute Total Mass & Centre of Mass||$m = m({}^{0}\\mathbf{Y}^{c}_0)$, $\\mathbf{p}_G = \\mathbf{c}({}^{0}\\mathbf{Y}^{c}_0)$', 8, 2.6, 'lib', impl='running')
    td(D, 'pG', 'pG', 9, 2.6)
    c(D, 'shift', 'Shift Momentum Map to the CoM||$\\mathbf{A}_{G,\\mathrm{lin}} = \\mathbf{A}_{O,\\mathrm{lin}}$\n$\\mathbf{A}_{G,\\mathrm{ang}} = \\mathbf{A}_{O,\\mathrm{ang}} - [\\mathbf{p}_G]_\\times\\mathbf{A}_{O,\\mathrm{lin}}$', 10, 1.8, 'lib', impl='running')
    td(D, 'AG', 'AG', 11, 1.8)
    D.g('g_cen', 'Centroidal Frame', ['com', 'pG', 'shift'], 'lib', extra=(0, 0, 40, 0))
    D.g('g_all', 'Centroidal Momentum Matrix', ['g_fwd', 'g_bwd', 'g_cen', 'AO', 'AG', 'q', 'model'], 'lib',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_mom', 'Observation', 12, 1.8, '5550')
    e = D.e
    e('x_obs', 'q'); e('x_model', 'model')
    e('q', 'fk'); e('model', 'fk'); e('fk', 'oMi')
    e('oMi', 'yw'); e('model', 'yw', entry='B'); e('yw', 'oY')
    e('oMi', 'jw'); e('model', 'jw'); e('jw', 'oS')
    e('oY', 'crb'); e('crb', 'Yc')
    e('Yc', 'ago'); e('oS', 'ago'); e('ago', 'AO')
    e('Yc', 'com'); e('com', 'pG')
    e('AO', 'shift'); e('pG', 'shift'); e('shift', 'AG'); e('AG', 'x_mom')
    D.priority = {('fk', 'oMi'), ('crb', 'Yc'), ('ago', 'AO'), ('shift', 'AG')}
    return D, FOLDER, 'x'



# =====================================================================
def mpc_ref_terrain():
    """Terrain Parameters (References → Prepare Terrain Parameters): where each foot last stood, the support
    points (terrain source T1 / T2), the least-squares terrain plane, then height, attitude and normal."""
    D = Diagram('x-terr', 'Terrain Parameters', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_obs', 'Observation', 0, 0.0, '5550')
    ext(D, 'model', 0, 1.0)
    ext(D, 'lrg', 0, 2.6, h=170)
    D.ext('x_bref', 'Base Reference Generation', 0, 4.4, '5550')
    td(D, 'q', 'qgen', 1, 0.0)
    td(D, 'model', 'model', 1, 1.0)
    td(D, 'sched', 'sched', 1, 2.1)
    td(D, 'fplan', 'fplan', 1, 3.1)
    dat(D, 'dbt', 1, 4.4, 'Desired Base Trajectory', 'Time-indexed pose', var='p_b^ref(t), ψ^ref(t)', status='verified')
    c(D, 'fk', 'Compute Foot Positions||$\\mathbf{p}_i = FK_i(\\mathbf{q})$', 2, 0.5, '5550', impl='implemented')
    td(D, 'pf', 'PW', 3, 0.5)
    c(D, 'sup', 'Keep Last Stance Positions||$\\mathbf{p}^{\\mathrm{sup}}_i = \\mathbf{p}_i$ if $c_i = 1$, else previous', 4, 0.5, '5550', impl='implemented')
    dat(D, 'psup', 5, 0.5, 'Support Positions', 'Vector (3,) ×4, world frame', var='p_i^sup', math=r'\mathbf{p}^{\mathrm{sup}}_i \in \mathbb{R}^3')
    c(D, 'spt', 'Build Terrain Support Points||$\\mathbf{s}_i = \\mathbf{p}^{\\mathrm{fh}}_i$ for a swing foot with a valid foothold (T2)\n$\\mathbf{s}_i = \\mathbf{p}^{\\mathrm{sup}}_i$ otherwise (T1: always)', 6, 1.5, '5550', impl='implemented')
    dat(D, 'sp', 7, 1.5, 'Terrain Support Points', 'Vector (3,) ×4, world frame', var='s_i', math=r'\mathbf{s}_i \in \mathbb{R}^3')
    c(D, 'fit', 'Fit Terrain Plane||$\\min_{a, b, c}\\ \\sum_i (a + b\\,s_{i,x} + c\\,s_{i,y} - s_{i,z} + r_{\\mathrm{foot}})^2$', 8, 1.5, '5550', impl='implemented')
    dat(D, 'pl', 9, 1.5, 'Terrain Plane', 'TerrainPlane (a, b, c), world frame', var='a, b, c', math=r'(a, b, c) \in \mathbb{R}^3')
    D.g('g_pl', 'Terrain Plane (source FlatGround / T1 / T2)', ['fk', 'pf', 'sup', 'psup', 'spt', 'sp', 'fit'], '5550', extra=(0, 0, 40, 0))
    c(D, 'hgt', 'Evaluate Terrain Height||$h = a + b\\,x^{\\mathrm{ref}} + c\\,y^{\\mathrm{ref}}$', 10, 0.2, '5550', impl='implemented')
    dat(D, 'h', 11, 0.2, 'Terrain Height', 'Scalar per sample, world frame', var='h_support', math=r'h \in \mathbb{R}')
    c(D, 'att', 'Align Base Attitude with Terrain||$s_x = b\\cos\\psi + c\\sin\\psi$, $s_y = -b\\sin\\psi + c\\cos\\psi$\n$\\theta = \\arctan(-s_x)$, $\\phi = \\arcsin(s_y/\\sqrt{1 + s_x^2 + s_y^2})$', 10, 2.0, '5550', impl='implemented')
    dat(D, 'pr', 11, 2.0, 'Terrain-Aligned Pitch & Roll', 'Vector (2,) per sample', var='θ, φ', math=r'(\theta, \phi) \in \mathbb{R}^2')
    c(D, 'nrm', 'Compute Terrain Normal||$\\mathbf{n} = (-b,\\ -c,\\ 1)/\\sqrt{1 + b^2 + c^2}$', 10, 3.8, '5550', impl='implemented')
    dat(D, 'n', 11, 3.8, 'Terrain Normal', 'Vector (3,), world frame', var='n', math=r'\mathbf{n} \in \mathbb{R}^3')
    D.g('g_use', 'Terrain Quantities', ['hgt', 'h', 'att', 'pr', 'nrm', 'n'], '5550', extra=(0, 0, 40, 0))
    D.g('g_all', 'Terrain Parameters', ['g_pl', 'g_use', 'pl', 'q', 'model', 'sched', 'fplan', 'dbt'], '5550',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_ttc', 'Construct Target Trajectories', 12, 1.1, '5550', h=170)
    D.ext('x_con', 'Constraints', 12, 3.8, '5550')
    D.ext('x_sw', 'Swing Reference Adaptation', 12, -0.6, '5550')
    e = D.e
    e('x_obs', 'q'); e('x_model', 'model'); e('x_lrg', 'sched'); e('x_lrg', 'fplan'); e('x_bref', 'dbt')
    e('q', 'fk'); e('model', 'fk'); e('fk', 'pf')
    e('pf', 'sup'); e('sched', 'sup'); e('psup', 'sup', entry='B'); e('sup', 'psup')
    e('psup', 'spt'); e('fplan', 'spt'); e('sched', 'spt'); e('spt', 'sp')
    e('sp', 'fit'); e('fit', 'pl')
    e('pl', 'hgt'); e('dbt', 'hgt'); e('hgt', 'h')
    e('pl', 'att'); e('dbt', 'att'); e('att', 'pr')
    e('pl', 'nrm'); e('nrm', 'n')
    e('h', 'x_ttc'); e('pr', 'x_ttc'); e('n', 'x_con'); e('psup', 'x_sw')
    D.priority = {('sp', 'fit'), ('fit', 'pl'), ('sup', 'psup')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_ref_swing():
    """Swing Reference Adaptation (References → Adapt Swing References): TerrainAwareReferenceManager::
    modifyReferences builds the mode schedule and the swing heights, then OCS2's swing planner turns them into
    vertical splines."""
    D = Diagram('x-swing', 'Swing Reference Adaptation', rowh=80)
    D.colgap = {1: 40, 2: 80, 6: 100}
    D.ext('x_mrt', 'MPC–MRT Execution', 0, 0.0, '5550')
    ext(D, 'lrg', 0, 1.5, h=170)
    D.ext('x_terr', 'Terrain Parameters', 0, 3.2, '5550')
    dat(D, 'hor', 1, 0.0, 'Solve Horizon', 'Scalar ×2', var='t_0, t_f', status='verified', math=r't_0,\ t_f \in \mathbb{R}')
    td(D, 'sched', 'sched', 1, 1.0)
    td(D, 'fplan', 'fplan', 1, 2.0)
    dat(D, 'psup', 1, 3.2, 'Support Positions', 'Vector (3,) ×4, world frame', var='p_i^sup', math=r'\mathbf{p}^{\mathrm{sup}}_i \in \mathbb{R}^3')
    c(D, 'ms', 'Build Mode Schedule for the Solve||ocs2::legged_robot::GaitSchedule::getModeSchedule()\n$\\mathcal{M} = \\mathrm{schedule}(t_0 - T_h,\\ t_f + T_h)$', 2, 0.5, 'lib', impl='running')
    td(D, 'msch', 'modesched', 3, 0.5)
    c(D, 'zh', 'Build Terrain-Aware Swing Heights (default)||$z^{\\mathrm{lo}}_i = p^{\\mathrm{sup}}_{i,z} - r_{\\mathrm{foot}}$, $z^{\\mathrm{td}}_i = p^{\\mathrm{fh}}_{i,z} - r_{\\mathrm{foot}}$', 4, 1.8, '5550', impl='implemented')
    c(D, 'zf', 'Use Flat-Ground Swing Heights (OCS2)||$z^{\\mathrm{lo}}_i = z^{\\mathrm{td}}_i = 0$', 4, 3.2, 'lib', impl='running')
    dat(D, 'zs', 5, 2.5, 'Lift-off & Touch-down Heights', 'SwingHeightSequences (4 feet × phases) ×2', var='z^lo, z^td')
    D.g('g_src', 'Swing Height Source (alternatives)', ['zh', 'zf'], '5550', extra=(0, 0, 40, 0))
    c(D, 'lt', 'Find Lift-off & Touch-down Times||$t_{\\mathrm{lo}}$: end of the last stance before the swing\n$t_{\\mathrm{td}}$: end of the last swing phase', 6, 0.5, 'lib', impl='running')
    dat(D, 'tt', 7, 0.5, 'Swing Phase Times', 'Scalar ×2 per foot and swing', var='t_lo, t_td')
    c(D, 'ks', 'Scale Short Swings||$\\kappa = \\min(1,\\ (t_{\\mathrm{td}} - t_{\\mathrm{lo}})/T_{\\mathrm{scale}})$', 8, 0.5, 'lib', impl='running')
    dat(D, 'kap', 9, 0.5, 'Swing Time Scale', 'Scalar per swing', var='κ', math=r'\kappa \in (0, 1]')
    c(D, 'nd', 'Set Spline Nodes||lift-off $(t_{\\mathrm{lo}}, z^{\\mathrm{lo}}, \\kappa v_{\\mathrm{lo}})$, touch-down $(t_{\\mathrm{td}}, z^{\\mathrm{td}}, \\kappa v_{\\mathrm{td}})$\napex $(\\bar{t},\\ \\min(z^{\\mathrm{lo}}, z^{\\mathrm{td}}) + \\kappa h_{\\mathrm{sw}},\\ 0)$', 6, 2.5, 'lib', impl='running')
    dat(D, 'nds', 7, 2.5, 'Spline Nodes', '3 nodes (t, z, ż) per swing')
    c(D, 'cub', 'Fit Cubic Hermite Segments||$z(r) = z_0 + \\Delta v_0 r + [3(z_1 - z_0) - \\Delta(2v_0 + v_1)]r^2$\n$\\qquad + [2(z_0 - z_1) + \\Delta(v_0 + v_1)]r^3$', 8, 2.5, 'lib', impl='running')
    dat(D, 'swf', 9, 2.5, 'Swing Reference Functions', 'Piecewise cubic ×4, world frame', var='z_i^ref(t), ż_i^ref(t)', status='verified')
    D.g('g_ocs2', 'OCS2 Swing Planner: update()', ['lt', 'tt', 'ks', 'kap', 'nd', 'nds', 'cub', 'swf'], 'lib',
        extra=(0, 0, 40, 0))
    D.g('g_all', 'Swing Reference Adaptation', ['ms', 'msch', 'g_src', 'zs', 'g_ocs2', 'hor', 'sched', 'fplan', 'psup'], '5550',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_pre', 'Pre-Computation', 10, 2.5, 'lib')
    D.ext('x_msc', 'Optimal Control Problem', 10, 0.5, '5550')
    e = D.e
    e('x_mrt', 'hor'); e('x_lrg', 'sched'); e('x_lrg', 'fplan'); e('x_terr', 'psup')
    e('hor', 'ms'); e('sched', 'ms'); e('ms', 'msch')
    e('msch', 'zh'); e('psup', 'zh'); e('fplan', 'zh'); e('hor', 'zh', entry='T')
    e('msch', 'zf'); e('zh', 'zs'); e('zf', 'zs')
    e('msch', 'lt'); e('lt', 'tt'); e('tt', 'ks'); e('ks', 'kap')
    e('tt', 'nd'); e('kap', 'nd'); e('zs', 'nd'); e('nd', 'nds'); e('nds', 'cub'); e('cub', 'swf')
    e('swf', 'x_pre'); e('msch', 'x_msc')
    D.priority = {('ms', 'msch'), ('nd', 'nds'), ('nds', 'cub'), ('cub', 'swf')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_ocp_pre():
    """Pre-Computation (OCP → Prepare Pre-Computation): ocs2::legged_robot::LeggedRobotPreComputation::request,
    called before each cost / constraint evaluation of a node."""
    D = Diagram('x-pre', 'Pre-Computation', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_sqp', 'SQP & HPIPM', 0, 0.0, 'lib')
    D.ext('x_sw', 'Swing Reference Adaptation', 0, 1.8, '5550')
    ext(D, 'cfg', 0, 3.0)
    dat(D, 'req', 1, 0.0, 'Request & Node', 'ocs2::RequestSet + (t, x, u)', var='request, t', status='verified')
    dat(D, 'swf', 1, 1.8, 'Swing Reference Functions', 'Piecewise cubic ×4, world frame', var='z_i^ref(t), ż_i^ref(t)', status='verified')
    dat(D, 'kp', 1, 3.0, 'Position Error Gain', 'Scalar (positionErrorGain)', var='k_p', status='verified', math=r'k_p \in \mathbb{R}')
    c(D, 'chk', 'Check Request Type||$\\mathrm{Cost} \\vee \\mathrm{Constraint} \\vee \\mathrm{SoftConstraint}$', 2, 0.0, 'lib', impl='running')
    dat(D, 'flag', 3, 0.0, 'Constraint Requested', 'Boolean', status='verified')
    c(D, 'smp', 'Sample Swing References||SwingTrajectoryPlanner::getZvelocityConstraint(), getZpositionConstraint()\n$\\dot{z}^{\\mathrm{ref}}_i(t)$, $z^{\\mathrm{ref}}_i(t)$', 2, 1.8, 'lib', impl='running')
    dat(D, 'zr', 3, 1.8, 'Swing References at t', 'Scalar ×2 per foot', var='z_i^ref, ż_i^ref', math=r'z^{\mathrm{ref}}_i,\ \dot{z}^{\mathrm{ref}}_i \in \mathbb{R}')
    c(D, 'cfgb', 'Build Normal-Velocity Configs||$\\mathbf{A}_v = (0, 0, 1)$, $b = -\\dot{z}^{\\mathrm{ref}}_i - k_p z^{\\mathrm{ref}}_i$\n$\\mathbf{A}_x = (0, 0, k_p)$ only if $k_p \\neq 0$', 4, 1.0, 'lib', impl='running')
    dat(D, 'cfgs', 5, 1.0, 'Normal-Velocity Configs', 'EndEffectorLinearConstraint::Config ×4', var='A_x, A_v, b')
    D.g('g_all', 'Pre-Computation (LeggedRobotPreComputation::request())', ['chk', 'flag', 'smp', 'zr', 'cfgb', 'cfgs', 'req', 'swf', 'kp'], 'lib',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_con', 'Constraints', 6, 1.0, '5550')
    e = D.e
    e('x_sqp', 'req'); e('x_sw', 'swf'); e('x_cfg', 'kp')
    e('req', 'chk'); e('chk', 'flag')
    e('req', 'smp'); e('swf', 'smp'); e('smp', 'zr')
    e('flag', 'cfgb'); e('zr', 'cfgb'); e('kp', 'cfgb'); e('cfgb', 'cfgs'); e('cfgs', 'x_con')
    return D, FOLDER, 'x'


# =====================================================================
def mpc_ocp_fk():
    """Foot Kinematics (OCP → Build Foot Kinematics): what ocs2::PinocchioEndEffectorKinematicsCppAd evaluates
    for each foot, from the centroidal state and input to the foot position and velocity."""
    D = Diagram('x-fk', 'Foot Kinematics', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_sqp', 'SQP & HPIPM', 0, 1.0, 'lib', h=170)
    ext(D, 'model', 0, 3.0)
    D.ext('x_cmm', 'Centroidal Momentum Matrix', 0, 4.2, 'lib')
    td(D, 'xs', 'xc', 1, 0.5)
    dat(D, 'u', 1, 1.5, 'Input', 'Vector (24,)', var='u = (f, q̇_j)', status='verified', math=r'\mathbf{u} \in \mathbb{R}^{24}')
    td(D, 'model', 'model', 1, 3.0)
    td(D, 'AG', 'AG', 1, 4.2)
    c(D, 'mq', 'Map State to Configuration||ocs2::CentroidalModelPinocchioMapping::getPinocchioJointPosition()\n$\\mathbf{q} = \\mathbf{x}[6{:}24]$', 2, 0.5, 'lib', impl='running')
    td(D, 'q', 'qgen', 3, 0.5)
    c(D, 'mv', 'Map State & Input to Generalized Velocity||getPinocchioJointVelocity()\n$\\mathbf{v}_b = \\mathbf{A}_b^{-1}(m\\,\\mathbf{x}[0{:}6] - \\mathbf{A}_j\\dot{\\mathbf{q}}_j)$, $\\mathbf{v}_j = \\dot{\\mathbf{q}}_j$', 2, 3.0, 'lib', impl='running')
    td(D, 'v', 'vgen', 3, 3.0)
    D.g('g_map', 'Centroidal → Pinocchio Mapping', ['mq', 'q', 'mv'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'fkp', 'Compute Foot Position||pinocchio::forwardKinematics(), updateFramePlacements()\n$\\mathbf{p}_i = \\mathrm{translation}({}^{0}\\mathbf{M}_{f_i}(\\mathbf{q}))$', 4, 0.5, 'lib', impl='running')
    td(D, 'pf', 'PW', 5, 0.5)
    c(D, 'jac', 'Compute Foot Jacobian||pinocchio::getFrameJacobian(), LOCAL_WORLD_ALIGNED\nlinear rows of $\\mathbf{J}_{f_i}(\\mathbf{q})$', 4, 1.9, 'lib', impl='running')
    dat(D, 'Ji', 5, 1.9, 'Foot Jacobian', 'Matrix (3, 18) per foot, world-aligned', var='J_i', math=r'\mathbf{J}_i \in \mathbb{R}^{3 \times 18}')
    c(D, 'fkv', 'Compute Foot Velocity||$\\dot{\\mathbf{p}}_i = \\mathbf{J}_i(\\mathbf{q})\\,\\mathbf{v}$', 6, 2.6, 'lib', impl='running')
    dat(D, 'pd', 7, 2.6, 'Foot Velocities', 'Vector (3,) ×4, world frame', var='ṗ_i', math=r'\dot{\mathbf{p}}_i \in \mathbb{R}^3')
    D.g('g_kin', 'Kinematics per Foot', ['fkp', 'pf', 'jac', 'Ji', 'fkv'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'tap', 'Package as Differentiable Functions||ocs2::PinocchioEndEffectorKinematicsCppAd\n$\\mathbf{p}_i(\\mathbf{x})$, $\\dot{\\mathbf{p}}_i(\\mathbf{x}, \\mathbf{u})$', 8, 1.5, 'lib', impl='running')
    dat(D, 'fkin', 9, 1.5, 'Foot Kinematics', 'EndEffectorKinematics ×4', var='p_i(x), ṗ_i(x, u)', status='verified')
    D.g('g_all', 'Foot Kinematics', ['g_map', 'v', 'g_kin', 'pd', 'tap', 'fkin', 'xs', 'u', 'model', 'AG'], 'lib',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_der', 'Derivative Generation', 10, 0.8, 'lib')
    D.ext('x_con', 'Constraints', 10, 2.2, '5550')
    e = D.e
    e('x_sqp', 'xs'); e('x_sqp', 'u'); e('x_model', 'model'); e('x_cmm', 'AG')
    e('xs', 'mq'); e('mq', 'q')
    e('xs', 'mv'); e('u', 'mv'); e('AG', 'mv'); e('mv', 'v')
    e('q', 'fkp'); e('model', 'fkp'); e('fkp', 'pf')
    e('q', 'jac'); e('model', 'jac'); e('jac', 'Ji')
    e('Ji', 'fkv'); e('v', 'fkv'); e('fkv', 'pd')
    e('pf', 'tap'); e('pd', 'tap'); e('tap', 'fkin'); e('fkin', 'x_der'); e('fkin', 'x_con')
    D.priority = {('mq', 'q'), ('fkp', 'pf'), ('tap', 'fkin')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_sqp_cad():
    """Derivative Generation (SQP → Generate CppAD Derivatives), both interchangeable paths: OCS2's CppAD code
    generation (default) and the building-block central finite differences."""
    D = Diagram('x-cad', 'Derivative Generation', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_ocp', 'Optimal Control Problem', 0, 1.6, '5550', h=170)
    D.ext('x_sqp', 'SQP Iterate', 0, 4.2, 'lib')
    dat(D, 'fn', 1, 1.6, 'Model Functions', 'flow map, foot kinematics, constraints', var='f(x, u)', status='verified')
    dat(D, 'z', 1, 4.2, 'Evaluation Point', 'Vector (48,)', var='z = (x_k, u_k)', status='verified', math=r'\mathbf{z} \in \mathbb{R}^{48}')
    c(D, 'tape', 'Record Operation Tape||CppAD::Independent(), ad_scalar_t\n$\\mathbf{y} = \\mathbf{f}(\\mathbf{z})$ on $\\mathbf{z} = (\\mathbf{x}, \\mathbf{u}) \\in \\mathbb{R}^{48}$', 2, 0.6, 'lib', impl='running')
    dat(D, 'tp', 3, 0.6, 'Operation Tape', 'CppAD::ADFun')
    c(D, 'gen', 'Generate Derivative Source (CppADCodeGen)||$\\partial\\mathbf{f}/\\partial\\mathbf{z}$ as C source', 4, 0.6, 'lib', impl='running')
    dat(D, 'src', 5, 0.6, 'Generated Source', 'C source')
    c(D, 'cmp', 'Compile or Load Model Library||ocs2::CppAdInterface', 6, 0.6, 'lib', impl='running')
    dat(D, 'so', 7, 0.6, 'Model Library', '<name>_lib.so in modelFolderCppAd', status='verified')
    c(D, 'eval', 'Evaluate Value & Jacobian||getLinearApproximation()\nsplit $\\partial\\mathbf{f}/\\partial\\mathbf{z}$ into $\\partial\\mathbf{f}/\\partial\\mathbf{x}$, $\\partial\\mathbf{f}/\\partial\\mathbf{u}$', 8, 2.4, 'lib', impl='running')
    D.g('g_cad', 'CppAD Code Generation (OCS2, default; once at startup)', ['tape', 'tp', 'gen', 'src', 'cmp'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'fd', 'Differentiate by Central Differences||computeFiniteDifferenceJacobian()\n$\\mathbf{J}[:, j] = (\\mathbf{f}(\\mathbf{z} + \\varepsilon\\mathbf{e}_j) - \\mathbf{f}(\\mathbf{z} - \\varepsilon\\mathbf{e}_j))/(2\\varepsilon)$', 2, 4.2, '5550', impl='implemented')
    D.g('g_fd', 'Finite Differences (building blocks; every node)', ['fd'], '5550', extra=(0, 0, 40, 0))
    dat(D, 'lin', 9, 3.3, 'Linear Approximation', 'ocs2::VectorFunctionLinearApproximation', var='f, ∂f/∂x, ∂f/∂u',
        math=r'\partial\mathbf{f}/\partial\mathbf{x},\ \partial\mathbf{f}/\partial\mathbf{u} \in \mathbb{R}^{n \times 24}')
    D.g('g_all', 'Derivative Generation', ['g_cad', 'so', 'eval', 'g_fd', 'lin', 'fn', 'z'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_lq', 'LQ Approximation', 10, 3.3, 'lib')
    e = D.e
    e('x_ocp', 'fn'); e('x_sqp', 'z')
    e('fn', 'tape'); e('tape', 'tp'); e('tp', 'gen'); e('gen', 'src'); e('src', 'cmp'); e('cmp', 'so')
    e('so', 'eval'); e('z', 'eval')
    e('fn', 'fd'); e('z', 'fd')
    e('eval', 'lin'); e('fd', 'lin'); e('lin', 'x_lq')
    D.priority = {('tape', 'tp'), ('gen', 'src'), ('cmp', 'so')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_sqp_lq():
    """LQ Approximation (SQP → Integrate Dynamics, Transcribe, Approximate LQ Subproblem): one node of
    ocs2::multiple_shooting::setupIntermediateNode and projectTranscription, on 3 worker threads."""
    D = Diagram('x-lq', 'LQ Approximation', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_it', 'SQP Iterate', 0, 0.6, 'lib', h=170)
    D.ext('x_der', 'Derivative Generation', 0, 2.6, 'lib')
    D.ext('x_obs', 'Observation', 0, 6.0, '5550')
    dat(D, 'Z', 1, 0.0, 'SQP Iterate', 'x_k, u_k, x_k+1', var='x_k, u_k', status='verified')
    dat(D, 'tg', 1, 1.2, 'Time Mesh', 'Vector (N+1,), event times included', var='t_k, Δt_k', math=r'\mathbf{t} \in \mathbb{R}^{n+1}')
    dat(D, 'lin', 1, 2.6, 'Linear Approximations', 'flow map, costs, constraints', var='∂f, ∂ℓ, ∂g', status='verified')
    dat(D, 'xest', 1, 6.0, 'Observed State', 'Vector (24,)', var='x_est', status='verified', math=r'\mathbf{x}_{\mathrm{est}} \in \mathbb{R}^{24}')
    # dynamics
    c(D, 'rk', 'Integrate Interval (RK2)||$\\mathbf{k}_1 = \\mathbf{f}(\\mathbf{x}_k, \\mathbf{u}_k)$, $\\mathbf{k}_2 = \\mathbf{f}(\\mathbf{x}_k + \\Delta t\\,\\mathbf{k}_1, \\mathbf{u}_k)$\n$\\mathbf{F}_k = \\mathbf{x}_k + \\frac{\\Delta t}{2}(\\mathbf{k}_1 + \\mathbf{k}_2)$', 2, 0.0, 'lib', impl='running')
    dat(D, 'Fk', 3, 0.0, 'Interval End State', 'Vector (24,)', var='F_k', math=r'\mathbf{F}_k \in \mathbb{R}^{24}')
    c(D, 'def', 'Compute Shooting Defect||$\\mathbf{b}_k = \\mathbf{F}_k(\\mathbf{x}_k, \\mathbf{u}_k) - \\mathbf{x}_{k+1}$', 4, 0.0, 'lib', impl='running')
    dat(D, 'bk', 5, 0.0, 'Shooting Defect', 'Vector (24,)', var='b_k', math=r'\mathbf{b}_k \in \mathbb{R}^{24}')
    c(D, 'sens', 'Propagate RK2 Sensitivities||$[\\mathbf{A}_k\\ \\mathbf{B}_k] = [\\mathbf{I}\\ \\mathbf{0}] + \\frac{\\Delta t}{2}([\\mathbf{A}_1\\ \\mathbf{B}_1] + [\\mathbf{A}_2\\ \\mathbf{B}_2]\\,\\mathbf{G}_1)$\n$\\mathbf{G}_1 = [\\mathbf{I} + \\Delta t\\,\\mathbf{A}_1\\ \\ \\Delta t\\,\\mathbf{B}_1;\\ \\mathbf{0}\\ \\ \\mathbf{I}]$', 2, 1.6, 'lib', impl='running')
    dat(D, 'AB', 3, 1.6, 'Linearized Interval Map', 'Matrix (24, 24) ×2', var='A_k, B_k', math=r'\mathbf{A}_k,\ \mathbf{B}_k \in \mathbb{R}^{24 \times 24}')
    D.g('g_dyn', 'Discretized Dynamics', ['rk', 'Fk', 'def', 'sens', 'AB'], 'lib', extra=(0, 0, 40, 0))
    # cost and constraints
    c(D, 'qc', 'Quadratize Stage Cost||Gauss-Newton, scaled by $\\Delta t_k$\n$c + \\mathbf{q}^{\\top}\\delta\\mathbf{x} + \\mathbf{r}^{\\top}\\delta\\mathbf{u} + \\frac{1}{2}\\delta\\mathbf{x}^{\\top}\\mathbf{Q}\\delta\\mathbf{x} + \\delta\\mathbf{u}^{\\top}\\mathbf{S}\\delta\\mathbf{x} + \\frac{1}{2}\\delta\\mathbf{u}^{\\top}\\mathbf{R}\\delta\\mathbf{u}$', 2, 3.2, 'lib', impl='running')
    dat(D, 'cq', 3, 3.2, 'Stage Cost Model', 'Q, S, R (24, 24); q, r (24,); c', var='Q, S, R, q, r, c')
    c(D, 'lc', 'Linearize Active Equalities||$\\mathbf{C}_k\\delta\\mathbf{x}_k + \\mathbf{D}_k\\delta\\mathbf{u}_k + \\mathbf{e}_k = \\mathbf{0}$', 2, 4.6, 'lib', impl='running')
    dat(D, 'CD', 3, 4.6, 'Linearized Equalities', 'Matrix (m_k, 24) ×2 + Vector (m_k,)', var='C_k, D_k, e_k',
        math=r'\mathbf{C}_k,\ \mathbf{D}_k \in \mathbb{R}^{m_k \times 24}')
    D.g('g_cc', 'Cost & Constraint Models', ['qc', 'lc'], 'lib', extra=(0, 0, 40, 0))
    # projection
    c(D, 'lu', 'Factor Input Jacobian (full-pivot LU)||$\\mathbf{D}_k\\mathbf{P}_{u,k} = \\mathbf{0}$\n$\\mathbf{P}_{x,k} = -\\mathbf{D}_k^{\\dagger}\\mathbf{C}_k$, $\\mathbf{p}_k = -\\mathbf{D}_k^{\\dagger}\\mathbf{e}_k$', 4, 4.6, 'lib', impl='running')
    dat(D, 'P', 5, 4.6, 'Projection Terms', 'Matrix (24, 8 + N_st), Matrix (24, 24), Vector (24,)', var='P_u,k, P_x,k, p_k')
    c(D, 'cov', 'Change Input Variables||$\\delta\\mathbf{u}_k = \\mathbf{P}_{x,k}\\delta\\mathbf{x}_k + \\mathbf{P}_{u,k}\\tilde{\\mathbf{u}}_k + \\mathbf{p}_k$\n$[\\tilde{\\mathbf{A}}_k\\ \\tilde{\\mathbf{B}}_k] = [\\mathbf{A}_k\\ \\mathbf{B}_k]\\mathbf{T}_k$, $\\tilde{\\mathbf{b}}_k = \\mathbf{b}_k + \\mathbf{B}_k\\mathbf{p}_k$, cost $\\mathbf{T}_k^{\\top}(\\cdot)\\mathbf{T}_k$', 6, 2.4, 'lib', impl='running')
    dat(D, 'ps', 7, 2.4, 'Projected Stage', 'Ã, B̃, b̃, Q̃, S̃, R̃, q̃, r̃ per node', var='Ã_k, B̃_k, b̃_k')
    D.g('g_proj', 'Equality Projection', ['lu', 'P', 'cov'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'x0', 'Eliminate Initial State||$\\delta\\mathbf{x}_0 = \\mathbf{x}_{\\mathrm{est}} - \\mathbf{x}_0$\n$\\tilde{\\mathbf{b}}_0 \\leftarrow \\tilde{\\mathbf{b}}_0 + \\tilde{\\mathbf{A}}_0\\delta\\mathbf{x}_0$, $\\tilde{\\mathbf{r}}_0 \\leftarrow \\tilde{\\mathbf{r}}_0 + \\tilde{\\mathbf{S}}_0\\delta\\mathbf{x}_0$', 8, 4.0, 'lib', impl='running')
    td(D, 'qp', 'qpmpc', 9, 4.0)
    D.g('g_all', 'LQ Approximation (per node, 3 threads)', ['g_dyn', 'bk', 'g_cc', 'cq', 'CD', 'g_proj', 'ps', 'x0', 'qp',
                                                         'Z', 'tg', 'lin', 'xest'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_qp', 'QP Solve (HPIPM)', 10, 4.0, 'lib', h=170)
    e = D.e
    e('x_it', 'Z'); e('x_it', 'tg'); e('x_der', 'lin'); e('x_obs', 'xest')
    e('Z', 'rk'); e('tg', 'rk'); e('rk', 'Fk'); e('Fk', 'def'); e('Z', 'def', entry='T'); e('def', 'bk')
    e('lin', 'sens'); e('tg', 'sens'); e('sens', 'AB')
    e('lin', 'qc'); e('Z', 'qc', entry='T'); e('qc', 'cq')
    e('lin', 'lc'); e('lc', 'CD')
    e('CD', 'lu'); e('lu', 'P')
    e('AB', 'cov'); e('bk', 'cov'); e('cq', 'cov'); e('P', 'cov', entry='B'); e('cov', 'ps')
    e('ps', 'x0'); e('xest', 'x0'); e('x0', 'qp'); e('qp', 'x_qp'); e('P', 'x_qp')
    D.priority = {('rk', 'Fk'), ('def', 'bk'), ('cov', 'ps'), ('x0', 'qp')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_sqp_qp():
    """QP Solve (HPIPM) (SQP → Solve QP): with the equalities projected and the inequalities soft, the stage
    QP has only the dynamics, so HPIPM's interior-point solve reduces to one Riccati factorization and
    rollout; then the full input step and the descent metric."""
    D = Diagram('x-hp', 'QP Solve (HPIPM)', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_lq', 'LQ Approximation', 0, 1.0, 'lib', h=170)
    td(D, 'qp', 'qpmpc', 1, 0.5)
    dat(D, 'P', 1, 1.5, 'Projection Terms', 'Matrix (24, 8 + N_st), Matrix (24, 24), Vector (24,)', var='P_u,k, P_x,k, p_k')
    c(D, 'arr', 'Pack OCP-QP Arrays||ocs2::HpipmInterface; $n_{x,0} = 0$\nper stage $\\tilde{\\mathbf{A}}_k, \\tilde{\\mathbf{B}}_k, \\tilde{\\mathbf{b}}_k, \\tilde{\\mathbf{Q}}_k, \\tilde{\\mathbf{S}}_k, \\tilde{\\mathbf{R}}_k, \\tilde{\\mathbf{q}}_k, \\tilde{\\mathbf{r}}_k$', 2, 0.5, 'lib', impl='running')
    dat(D, 'oq', 3, 0.5, 'Structured OCP-QP', 'HPIPM d_ocp_qp')
    c(D, 'ric', 'Factor Riccati Recursion||$k = N, \\dots, 0$\n$\\mathbf{K}_k = -(\\tilde{\\mathbf{R}}_k + \\tilde{\\mathbf{B}}_k^{\\top}\\mathbf{P}_{k+1}\\tilde{\\mathbf{B}}_k)^{-1}(\\tilde{\\mathbf{S}}_k + \\tilde{\\mathbf{B}}_k^{\\top}\\mathbf{P}_{k+1}\\tilde{\\mathbf{A}}_k)$\n$\\mathbf{P}_k = \\tilde{\\mathbf{Q}}_k + \\tilde{\\mathbf{A}}_k^{\\top}\\mathbf{P}_{k+1}\\tilde{\\mathbf{A}}_k + (\\tilde{\\mathbf{S}}_k + \\tilde{\\mathbf{B}}_k^{\\top}\\mathbf{P}_{k+1}\\tilde{\\mathbf{A}}_k)^{\\top}\\mathbf{K}_k$', 4, 0.5, 'lib', impl='running')
    dat(D, 'fac', 5, 0.5, 'Riccati Factors', 'P_k, K_k, k_k per stage', var='P_k, K_k, k_k')
    c(D, 'fwd', 'Roll Out the Step||$\\tilde{\\mathbf{u}}_k = \\mathbf{K}_k\\delta\\mathbf{x}_k + \\mathbf{k}_k$\n$\\delta\\mathbf{x}_{k+1} = \\tilde{\\mathbf{A}}_k\\delta\\mathbf{x}_k + \\tilde{\\mathbf{B}}_k\\tilde{\\mathbf{u}}_k + \\tilde{\\mathbf{b}}_k$', 6, 0.5, 'lib', impl='running')
    dat(D, 'st', 7, 0.5, 'Projected QP Step', 'δx_k, ũ_k per node', var='δx_k, ũ_k')
    c(D, 'chk', 'Check HPIPM Status', 6, 2.0, 'lib', impl='running')
    dat(D, 'stat', 7, 2.0, 'HPIPM Status', 'hpipm_status', status='verified')
    D.g('g_hp', 'HPIPM Interior Point (no inequalities: one Newton step)', ['arr', 'oq', 'ric', 'fac', 'fwd', 'chk'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'rem', 'Recover Full Input Step||ocs2::multiple_shooting::Helpers\n$\\delta\\mathbf{u}_k = \\mathbf{P}_{u,k}\\tilde{\\mathbf{u}}_k + \\mathbf{P}_{x,k}\\delta\\mathbf{x}_k + \\mathbf{p}_k$', 8, 1.2, 'lib', impl='running')
    td(D, 'dZ', 'dZ', 9, 1.2)
    c(D, 'dA', 'Compute Descent Metric||$\\Delta_A = \\sum_k \\tilde{\\mathbf{q}}_k^{\\top}\\delta\\mathbf{x}_k + \\tilde{\\mathbf{r}}_k^{\\top}\\tilde{\\mathbf{u}}_k$', 8, 2.6, 'lib', impl='running')
    dat(D, 'DA', 9, 2.6, 'Descent Metric', 'Scalar', var='Δ_A', math=r'\Delta_A \in \mathbb{R}')
    D.g('g_all', 'QP Solve (HPIPM)', ['g_hp', 'st', 'stat', 'rem', 'dZ', 'dA', 'DA', 'qp', 'P'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_ls', 'Step-Length Search', 10, 1.9, 'lib', h=170)
    D.ext('x_pol', 'Policy Generation', 8, 4.0, 'lib')
    e = D.e
    e('x_lq', 'qp'); e('x_lq', 'P')
    e('qp', 'arr'); e('arr', 'oq'); e('oq', 'ric'); e('ric', 'fac'); e('fac', 'fwd'); e('oq', 'fwd', entry='T'); e('fwd', 'st')
    e('fwd', 'chk'); e('chk', 'stat')
    e('st', 'rem'); e('P', 'rem'); e('stat', 'rem'); e('rem', 'dZ')
    e('st', 'dA'); e('qp', 'dA'); e('dA', 'DA')
    e('dZ', 'x_ls'); e('DA', 'x_ls'); e('fac', 'x_pol')
    D.priority = {('arr', 'oq'), ('oq', 'ric'), ('ric', 'fac'), ('fac', 'fwd'), ('fwd', 'st'), ('rem', 'dZ')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_sqp_ls():
    """Step-Length Search (SQP → Search Step Length): OCS2's filter line search with backtracking, then the
    convergence checks."""
    D = Diagram('x-ls', 'Step-Length Search', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_qp', 'QP Solve (HPIPM)', 0, 1.0, 'lib', h=170)
    D.ext('x_it', 'SQP Iterate', 0, 3.0, 'lib')
    td(D, 'dZ', 'dZ', 1, 0.5)
    dat(D, 'DA', 1, 1.5, 'Descent Metric', 'Scalar', var='Δ_A', math=r'\Delta_A \in \mathbb{R}')
    dat(D, 'Z', 1, 3.0, 'SQP Iterate', 'State and input trajectories', var='Z_j', status='verified')
    c(D, 'cand', 'Form Candidate||$\\mathbf{Z}(\\alpha) = \\mathbf{Z}_j + \\alpha\\,\\Delta\\mathbf{Z}_j$, first $\\alpha = 1$', 2, 2.0, 'lib', impl='running')
    dat(D, 'Zc', 3, 2.0, 'Candidate Trajectories', 'x(α), u(α)', var='Z(α)')
    c(D, 'perf', 'Evaluate Performance Index||ocs2::SqpSolver::computePerformance()\n$\\mathbf{F}_k$, $\\ell$, $\\mathbf{g}_{\\mathrm{eq}}$ at $\\mathbf{Z}(\\alpha)$', 4, 2.0, 'lib', impl='running')
    dat(D, 'met', 5, 2.0, 'Node Metrics', 'ocs2::Metrics per node', var='cost, b_k, e_k, h_k')
    c(D, 'mer', 'Compute Merit||$\\Phi = \\sum_k \\Delta t_k\\,\\ell(\\mathbf{x}_k, \\mathbf{u}_k, t_k)$', 6, 1.2, 'lib', impl='running')
    dat(D, 'Phi', 7, 1.2, 'Merit', 'Scalar', var='Φ', math=r'\Phi \in \mathbb{R}')
    c(D, 'vio', 'Compute Constraint Violation||$g = \\sqrt{\\|\\mathbf{x}_{\\mathrm{est}} - \\mathbf{x}_0\\|^2 + \\sum_k \\Delta t_k(\\|\\mathbf{b}_k\\|^2 + \\|\\mathbf{e}_k\\|^2)}$', 6, 2.8, 'lib', impl='running')
    dat(D, 'g', 7, 2.8, 'Constraint Violation', 'Scalar', var='g', math=r'g \in \mathbb{R}_{\geq 0}')
    c(D, 'acc', 'Apply Filter Acceptance||accept if $g_{j+1} < (1 - \\gamma_c)g_j$ or $\\Phi_{j+1} < \\Phi_j - \\gamma_c g_j$\nArmijo $\\Phi_{j+1} < \\Phi_j + \\eta\\,\\alpha\\,\\Delta_A$ when $g < g_{\\min}$', 8, 2.0, 'lib', impl='running')
    dat(D, 'dec', 9, 2.0, 'Step Decision', 'accept / reject / zero step')
    c(D, 'bt', 'Halve Step Length||$\\alpha \\leftarrow 0.5\\,\\alpha$; stop below $10^{-4}$', 8, 3.8, 'lib', impl='running')
    dat(D, 'al', 9, 3.8, 'Step Length', 'Scalar', var='α', math=r'\alpha \in (0, 1]')
    D.g('g_ls', 'Filter Line Search (backtracking)', ['cand', 'Zc', 'perf', 'met', 'mer', 'Phi', 'vio', 'g', 'acc', 'bt'], 'lib', extra=(0, 0, 40, 30))
    c(D, 'conv', 'Check Convergence||$j + 1 \\geq N_{\\mathrm{sqp}}$ ($N_{\\mathrm{sqp}} = 1$ on the Go2)', 10, 2.0, 'lib', impl='running')
    dat(D, 'Zn', 11, 2.0, 'Accepted Iterate', 'State and input trajectories', var='Z_j+1', status='verified')
    D.g('g_all', 'Step-Length Search', ['g_ls', 'dec', 'al', 'conv', 'Zn', 'dZ', 'DA', 'Z'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_pol', 'Policy Generation', 12, 2.0, 'lib')
    e = D.e
    e('x_qp', 'dZ'); e('x_qp', 'DA'); e('x_it', 'Z')
    e('Z', 'cand'); e('dZ', 'cand'); e('al', 'cand', entry='B'); e('cand', 'Zc')
    e('Zc', 'perf'); e('perf', 'met')
    e('met', 'mer'); e('met', 'vio'); e('mer', 'Phi'); e('vio', 'g')
    e('Phi', 'acc'); e('g', 'acc'); e('DA', 'acc', entry='T'); e('acc', 'dec')
    e('dec', 'bt'); e('bt', 'al')
    e('dec', 'conv'); e('Zc', 'conv', entry='T'); e('conv', 'Zn'); e('Zn', 'x_pol')
    D.priority = {('cand', 'Zc'), ('perf', 'met'), ('acc', 'dec'), ('conv', 'Zn')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_sqp_pol():
    """Policy Generation (SQP → Generate Policy): the primal solution and its controller; the Riccati feedback
    is the alternative that useFeedbackPolicy would switch on."""
    D = Diagram('x-pol', 'Policy Generation', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_ls', 'Step-Length Search', 0, 0.5, 'lib')
    D.ext('x_qp', 'QP Solve (HPIPM)', 0, 2.5, 'lib', h=170)
    dat(D, 'Zn', 1, 0.5, 'Accepted Iterate', 'State and input trajectories', var='Z_j+1', status='verified')
    dat(D, 'tg', 1, 1.5, 'Time Mesh', 'Vector (N+1,), event times included', var='t_k', math=r'\mathbf{t} \in \mathbb{R}^{n+1}')
    dat(D, 'fac', 1, 2.5, 'Riccati Factors', 'P_k, K_k, k_k per stage', var='P_k, K_k, k_k')
    dat(D, 'P', 1, 3.5, 'Projection Terms', 'Matrix (24, 8 + N_st), Matrix (24, 24), Vector (24,)', var='P_u,k, P_x,k, p_k')
    c(D, 'prim', 'Build Primal Solution||ocs2::multiple_shooting::toPrimalSolution()', 2, 1.0, 'lib', impl='running')
    dat(D, 'ps', 3, 1.0, 'Primal Solution', 'ocs2::PrimalSolution', var='t_k, x_k, u_k, mode schedule', status='verified')
    c(D, 'ff', 'Wrap Feedforward Controller (default)||$\\mathbf{u}(t)$ interpolated from $\\mathbf{u}_k$', 4, 1.0, 'lib', impl='running')
    c(D, 'fb', 'Build Riccati Feedback Controller (alternative)||$\\mathbf{K}_k = \\mathbf{P}_{u,k}\\tilde{\\mathbf{K}}_k + \\mathbf{P}_{x,k}$\n$\\mathbf{u}(t, \\mathbf{x}) = \\mathbf{u}_{\\mathrm{ff}}(t) + \\mathbf{K}(t)\\,\\mathbf{x}$', 4, 3.0, 'lib', impl='available')
    D.g('g_ctl', 'Controller (alternatives)', ['ff', 'fb'], 'lib', extra=(0, 0, 40, 0))
    dat(D, 'ctl', 5, 2.0, 'Controller', 'ocs2::FeedforwardController or ocs2::LinearController')
    c(D, 'pk', 'Package Policy', 6, 1.5, 'lib', impl='running')
    td(D, 'pol', 'policy', 7, 1.5)
    D.g('g_all', 'Policy Generation', ['prim', 'ps', 'g_ctl', 'ctl', 'pk', 'pol', 'Zn', 'tg', 'fac', 'P'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_mrt', 'MPC–MRT Execution', 8, 1.5, '5550')
    e = D.e
    e('x_ls', 'Zn'); e('x_ls', 'tg'); e('x_qp', 'fac'); e('x_qp', 'P')
    e('Zn', 'prim'); e('tg', 'prim'); e('prim', 'ps')
    e('ps', 'ff'); e('ps', 'fb'); e('fac', 'fb'); e('P', 'fb')
    e('ff', 'ctl'); e('fb', 'ctl')
    e('ps', 'pk'); e('ctl', 'pk'); e('pk', 'pol'); e('pol', 'x_mrt')
    D.priority = {('prim', 'ps'), ('pk', 'pol')}
    return D, FOLDER, 'x'


# =====================================================================
def mpc_mrt_adv():
    """MPC Update (MPC–MRT Execution → advanceMpc()): what one timer tick of MpcNode runs through
    updateMpc → ocs2::SqpMpc::run (MPC_BASE::run, SolverBase::run), then getMpcPolicy and the mpc_policy topic.
    OCS2's MPC_MRT_Interface::copyToBuffer is not used: the MPC is a node."""
    D = Diagram('x-adv', 'MPC Update', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_obs', 'Observation', 0, 0.0, '5550')
    D.ext('x_ref', 'References', 0, 2.2, '5550', h=170)
    D.ext('x_sqp_o', 'SQP & HPIPM', 0, 5.0, 'lib')
    td(D, 'obs', 'obs', 1, 0.0)
    td(D, 'tgt', 'targets', 1, 1.7)
    td(D, 'msc', 'modesched', 1, 2.7)
    dat(D, 'prev', 1, 5.0, 'Previous Primal Solution', 'ocs2::PrimalSolution', var='t_i, x_i, u_i', status='verified')
    c(D, 'rst', 'Apply Reset Rule||ocs2::MPC_BASE::run()\n$t_{\\mathrm{obs}} \\geq t_f^{\\mathrm{prev}} \\vee t_{\\mathrm{obs}} < t_{\\mathrm{last}}$\n$t_f = t_{\\mathrm{obs}} + T_h$', 2, 0.0, 'lib', impl='running')
    dat(D, 'hor', 3, 0.0, 'Solve Horizon', 'Scalar ×2 + reset flag', var='t_0, t_f', math=r't_0,\ t_f \in \mathbb{R}')
    c(D, 'pre', 'Run Reference Pre-Solve||ocs2::ReferenceManager::preSolverRun()', 4, 1.6, 'lib', impl='running')
    td(D, 'refs', 'refs', 5, 1.6)
    c(D, 'spr', 'Spread Previous Solution||ocs2::trajectorySpread()', 4, 4.0, 'lib', impl='running')
    dat(D, 'sp', 5, 4.0, 'Spread Solution', 'ocs2::PrimalSolution')
    c(D, 'ini', 'Initialize Node Trajectories (warm start)||$\\mathbf{x}_k = \\mathbf{x}^{\\mathrm{prev}}(t_k)$, $\\mathbf{u}_k = \\mathbf{u}^{\\mathrm{prev}}(t_k)$', 6, 4.0, 'lib', impl='running')
    dat(D, 'Z0', 7, 4.0, 'Initial Iterate', 'x_k, u_k on the new time mesh', var='Z_0')
    D.g('g_run', 'MPC_BASE::run() → SqpSolver::run()', ['rst', 'hor', 'pre', 'refs', 'spr', 'sp', 'ini'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'gp', 'Get MPC Policy||getMpcPolicy()', 2, 6.6, '5550', impl='implemented')
    td(D, 'pol', 'policy', 3, 6.6)
    c(D, 'pub', 'Publish Policy||MpcNode, topic mpc_policy', 4, 6.6, '5550', impl='implemented')
    D.g('g_pub', 'Policy Output (MpcNode)', ['gp', 'pol', 'pub'], '5550', extra=(0, 0, 40, 0))
    D.g('g_all', 'MPC Update (updateMpc(), one timer tick)', ['g_run', 'Z0', 'g_pub', 'obs', 'tgt', 'msc', 'prev'], '5550',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_sw', 'Swing Reference Adaptation', 8, 0.0, '5550')
    D.ext('x_sqp', 'SQP & HPIPM', 8, 2.8, 'lib', h=170)
    D.ext('x_wbc', 'WBC', 8, 6.6, '5550')
    e = D.e
    e('x_obs', 'obs'); e('x_ref', 'tgt'); e('x_ref', 'msc'); e('x_sqp_o', 'prev')
    e('obs', 'rst'); e('rst', 'hor'); e('hor', 'x_sw')
    e('hor', 'pre'); e('tgt', 'pre'); e('msc', 'pre'); e('pre', 'refs')
    e('prev', 'spr'); e('refs', 'spr', entry='T'); e('spr', 'sp')
    e('sp', 'ini'); e('obs', 'ini', entry='T'); e('ini', 'Z0')
    e('Z0', 'x_sqp'); e('refs', 'x_sqp'); e('obs', 'x_sqp')
    e('prev', 'gp'); e('gp', 'pol'); e('pol', 'pub'); e('pub', 'x_wbc')
    D.priority = {('rst', 'hor'), ('pre', 'refs'), ('spr', 'sp'), ('ini', 'Z0'), ('gp', 'pol')}
    return D, FOLDER, 'x'


TREE = [
    ('mpc_obs_cmm', mpc_obs_cmm, 'mpc_obs', 'Centroidal Momentum Matrix', 'sub'),
    ('mpc_ref_terrain', mpc_ref_terrain, 'mpc_ref', 'Terrain Parameters', 'sub'),
    ('mpc_ref_swing', mpc_ref_swing, 'mpc_ref', 'Swing Reference Adaptation', 'sub'),
    ('mpc_ocp_pre', mpc_ocp_pre, 'mpc_ocp', 'Pre-Computation', 'sub'),
    ('mpc_ocp_fk', mpc_ocp_fk, 'mpc_ocp', 'Foot Kinematics', 'sub'),
    ('mpc_sqp_cad', mpc_sqp_cad, 'mpc_sqp', 'Derivative Generation', 'sub'),
    ('mpc_sqp_lq', mpc_sqp_lq, 'mpc_sqp', 'LQ Approximation', 'sub'),
    ('mpc_sqp_qp', mpc_sqp_qp, 'mpc_sqp', 'QP Solve (HPIPM)', 'sub'),
    ('mpc_sqp_ls', mpc_sqp_ls, 'mpc_sqp', 'Step-Length Search', 'sub'),
    ('mpc_sqp_pol', mpc_sqp_pol, 'mpc_sqp', 'Policy Generation', 'sub'),
    ('mpc_mrt_adv', mpc_mrt_adv, 'mpc_mrt', 'MPC Update', 'sub'),
]
