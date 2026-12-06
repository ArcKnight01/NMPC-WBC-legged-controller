"""WBC split into model evaluation (desired, measured), constraints, tracking tasks, QP assembly and
QP solve & torque extraction (package terrain_aware_legged_wbc), registered as an alternative of the
WBC component so the repository's Constraints / Cost / Weighted QP split stays as it is.
Decision vector z = (v_dot, f, tau) in R^42 (18 + 12 + 12). Function names are in README.md."""
from dhelp import Diagram, T, c, dat, ext, td

FOLDER = 'high level/components/WBC'


def _mterms(D, col, row0, fm=True):
    """The measured model terms as four (or five) stacked data boxes."""
    td(D, 'M', 'Mq', col, row0)
    td(D, 'b', 'bqv', col, row0 + 1.0)
    td(D, 'J', 'Jf', col, row0 + 2.0)
    td(D, 'Jd', 'Jd', col, row0 + 3.0)
    if fm:
        dat(D, 'fm', col, row0 + 4.0, 'Measured Foot Motion', 'Matrix (3, 4) ×2, world frame', var='p_i, ṗ_i',
            math=r'\mathbf{P},\ \dot{\mathbf{P}} \in \mathbb{R}^{3 \times 4}')


# =====================================================================
def wbcs():
    """Overview: model evaluation on the left, then constraints and tracking tasks in parallel, QP assembly,
    and the solve with torque extraction."""
    D = Diagram('w-split', 'WBC', rowh=80)
    D.colgap = {1: 40, 2: 80}
    ext(D, 'mpc', 0, 1.0, h=250)
    ext(D, 'se', 0, 3.6, h=170)
    ext(D, 'model', 0, 5.2)
    ext(D, 'terr', 0, 6.2)
    td(D, 'xs', 'xs', 1, 0.0)
    td(D, 'us', 'us', 1, 1.0)
    td(D, 'mode', 'modestar', 1, 2.0)
    td(D, 'xr', 'xrbd', 1, 3.1)
    td(D, 'cm', 'cmeas', 1, 4.1)
    td(D, 'model', 'model', 1, 5.2)
    td(D, 'cgc', 'cgeo_c', 1, 6.2)
    c(D, 'dme', 'Evaluate Desired Model', 2, 0.5, '5550', impl='implemented')
    dat(D, 'dt', 3, 0.5, 'Desired Model Terms', 'DesiredModelTerms + momentum rate', var='p_i*, ṗ_i*, A_G, Ȧ_G, ḣ_G*')
    c(D, 'mme', 'Evaluate Measured Model', 2, 3.1, '5550', impl='implemented')
    dat(D, 'mt', 3, 3.1, 'Measured Model Terms', 'MeasuredModelTerms', var='M, b, J, J̇v, p_i, ṗ_i')
    D.g('g_mod', 'Model Evaluation', ['dme', 'dt', 'mme', 'mt'], '5550', extra=(0, 0, 40, 0))
    c(D, 'tasks', 'Formulate Weighted Tracking Tasks', 4, 1.0, '5550', impl='implemented')
    td(D, 'wt', 'wtasks', 5, 1.0)
    D.g('g_task', 'Tracking Tasks', ['tasks'], '5550')
    c(D, 'hc', 'Formulate Hard Constraints', 4, 4.4, '5550', impl='implemented')
    td(D, 'hard', 'hard', 5, 4.4)
    D.g('g_con', 'Constraints', ['hc'], '5550')
    c(D, 'qpa', 'Assemble Weighted QP', 6, 2.7, '5550', impl='implemented')
    td(D, 'qp', 'qpwbc', 7, 2.7)
    D.g('g_qpa', 'QP Assembly', ['qpa'], '5550')
    c(D, 'qpo', 'Solve QP (qpOASES)', 8, 2.7, 'lib', impl='stub')
    td(D, 'zs', 'zstar', 9, 2.7)
    c(D, 'tx', 'Check Solution & Extract Torques', 10, 2.7, '5550', impl='stub')
    td(D, 'tau', 'tauff', 11, 2.7)
    D.g('g_tx', 'QP Solve & Torque Extraction', ['qpo', 'zs', 'tx'], '5550')
    D.g('g_all', 'WBC', ['g_mod', 'g_task', 'g_con', 'g_qpa', 'g_tx', 'wt', 'hard', 'qp', 'tau', 'xs', 'us', 'mode', 'xr', 'cm',
                         'model', 'cgc'], '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_exe', 'Execution Interface', 12, 2.7, 'lib')
    e = D.e
    e('x_mpc', 'xs'); e('x_mpc', 'us'); e('x_mpc', 'mode'); e('x_se', 'xr'); e('x_se', 'cm'); e('x_model', 'model'); e('x_terr', 'cgc')
    e('xs', 'dme'); e('us', 'dme'); e('model', 'dme'); e('dme', 'dt')
    e('xr', 'mme'); e('model', 'mme'); e('mme', 'mt')
    e('dt', 'tasks'); e('mt', 'tasks'); e('mode', 'tasks'); e('us', 'tasks'); e('tasks', 'wt')
    e('mt', 'hc'); e('mode', 'hc'); e('cm', 'hc'); e('cgc', 'hc'); e('hc', 'hard')
    e('wt', 'qpa'); e('hard', 'qpa'); e('qpa', 'qp'); e('qp', 'qpo'); e('qpo', 'zs'); e('zs', 'tx'); e('hard', 'tx', entry='B')
    e('tx', 'tau'); e('tau', 'x_exe')
    D.priority = {('qpa', 'qp'), ('qp', 'qpo'), ('qpo', 'zs'), ('zs', 'tx'), ('tx', 'tau')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_model():
    """Model Evaluation: the desired model from the MPC policy and the measured model from the estimate, on
    separate Pinocchio data so neither overwrites the other."""
    D = Diagram('w-model', 'Model Evaluation', rowh=80)
    D.colgap = {1: 40, 2: 80}
    ext(D, 'mpc', 0, 0.5, h=170)
    ext(D, 'model', 0, 2.2)
    ext(D, 'se', 0, 3.6)
    td(D, 'xs', 'xs', 1, 0.0)
    td(D, 'us', 'us', 1, 1.0)
    td(D, 'model', 'model', 1, 2.2)
    td(D, 'xr', 'xrbd', 1, 3.6)
    c(D, 'dme', 'Evaluate Desired Model', 2, 0.5, '5550', impl='implemented')
    td(D, 'Ps', 'Pstar', 3, -0.5)
    dat(D, 'AGd', 3, 0.5, 'Desired Centroidal Map', 'Matrix (6, 18) ×2', var='A_G, Ȧ_G', math=r'\mathbf{A}_G,\ \dot{\mathbf{A}}_G \in \mathbb{R}^{6 \times 18}')
    dat(D, 'hds', 3, 1.5, 'Desired Momentum Rate', 'Vector (6,)', var='ḣ_G*', math=r'\dot{\mathbf{h}}_G^{*} \in \mathbb{R}^6')
    td(D, 'fs', 'fstar', 3, 2.5)
    D.g('g_des', 'Desired Model (pinocchio::Data, desired)', ['dme'], '5550')
    c(D, 'mme', 'Evaluate Measured Model', 2, 4.6, '5550', impl='implemented')
    _mterms(D, 3, 3.6)
    D.g('g_meas', 'Measured Model (pinocchio::Data, measured)', ['mme'], '5550')
    D.g('g_all', 'Model Evaluation', ['g_des', 'g_meas', 'Ps', 'AGd', 'hds', 'fs', 'M', 'b', 'J', 'Jd', 'fm', 'xs', 'us', 'model', 'xr'],
        '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_task', 'Tracking Tasks', 4, 1.0, '5550', h=250)
    D.ext('x_con', 'Constraints', 4, 4.6, '5550', h=250)
    e = D.e
    e('x_mpc', 'xs'); e('x_mpc', 'us'); e('x_model', 'model'); e('x_se', 'xr')
    e('xs', 'dme'); e('us', 'dme'); e('model', 'dme')
    e('dme', 'Ps'); e('dme', 'AGd'); e('dme', 'hds'); e('dme', 'fs')
    e('xr', 'mme'); e('model', 'mme')
    e('mme', 'M'); e('mme', 'b'); e('mme', 'J'); e('mme', 'Jd'); e('mme', 'fm')
    e('Ps', 'x_task'); e('AGd', 'x_task'); e('hds', 'x_task'); e('fs', 'x_task'); e('fm', 'x_task'); e('J', 'x_task')
    e('M', 'x_con'); e('b', 'x_con'); e('Jd', 'x_con')
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_des():
    """Desired Model (WbcCost blocks 1-5 and the planned forces): the desired configuration and velocity from
    the planned centroidal state, then the desired model terms on their own Pinocchio data."""
    D = Diagram('w-des', 'Desired Model', rowh=80)
    D.colgap = {1: 40, 2: 80}
    ext(D, 'mpc', 0, 1.0, h=170)
    ext(D, 'model', 0, 3.0)
    td(D, 'xs', 'xs', 1, 0.5)
    td(D, 'us', 'us', 1, 1.5)
    td(D, 'model', 'model', 1, 3.0)
    c(D, 'gq', 'Get Desired Configuration||$\\mathbf{q}^{*} = \\mathbf{x}^{*}[6{:}24]$', 2, 0.0, '5550', impl='implemented')
    dat(D, 'qs', 3, 0.0, 'Desired Configuration', 'Vector (18,)', var='q*', math=r'\mathbf{q}^{*} \in \mathbb{R}^{18}')
    c(D, 'pcm', 'Compute Preliminary Centroidal Map||pinocchio::computeCentroidalMap()\n$\\mathbf{A}_G(\\mathbf{q}^{*}) = [\\mathbf{A}_b\\ \\ \\mathbf{A}_j]$', 4, 0.0, 'lib', impl='running')
    td(D, 'AG0', 'AG', 5, 0.0)
    c(D, 'gv', 'Compute Desired Generalized Velocity||$\\dot{\\mathbf{q}}^{*}_b = \\mathbf{A}_b^{-1}(m\\,\\mathbf{x}^{*}[0{:}6] - \\mathbf{A}_j\\mathbf{u}^{*}[12{:}24])$\n$\\dot{\\mathbf{q}}^{*}_j = \\mathbf{u}^{*}[12{:}24]$', 6, 1.0, '5550', impl='implemented')
    dat(D, 'qds', 7, 1.0, 'Desired Generalized Velocity', 'Vector (18,)', var='q̇*', math=r'\dot{\mathbf{q}}^{*} \in \mathbb{R}^{18}')
    D.g('g_gen', 'Desired Generalized State', ['gq', 'qs', 'pcm', 'AG0', 'gv'], '5550', extra=(0, 0, 40, 0))
    c(D, 'dcm', 'Compute Desired Centroidal Map & Rate||pinocchio::dccrba()\n$\\mathbf{A}_G(\\mathbf{q}^{*}),\\ \\dot{\\mathbf{A}}_G(\\mathbf{q}^{*}, \\dot{\\mathbf{q}}^{*})$', 2, 2.6, 'lib', impl='running')
    dat(D, 'AGd', 3, 2.6, 'Desired Centroidal Map', 'Matrix (6, 18) ×2', var='A_G, Ȧ_G', math=r'\mathbf{A}_G,\ \dot{\mathbf{A}}_G \in \mathbb{R}^{6 \times 18}')
    c(D, 'dcom', 'Compute Desired Centre of Mass||pinocchio::centerOfMass()\n$\\mathbf{p}_G^{*} = \\mathbf{p}_G(\\mathbf{q}^{*})$', 2, 3.8, 'lib', impl='running')
    dat(D, 'pGs', 3, 3.8, 'Desired Centre of Mass', 'Vector (3,), world frame', var='p_G*', math=r'\mathbf{p}_G^{*} \in \mathbb{R}^3')
    c(D, 'dfk', 'Compute Desired Foot Motion||pinocchio::forwardKinematics(), getFrameJacobian()\n$\\mathbf{p}_i^{*} = FK_i(\\mathbf{q}^{*})$, $\\dot{\\mathbf{p}}_i^{*} = \\mathbf{J}_i(\\mathbf{q}^{*})\\dot{\\mathbf{q}}^{*}$', 2, 5.0, 'lib', impl='running')
    td(D, 'Ps', 'Pstar', 3, 5.0)
    D.g('g_terms', 'Desired Model Terms (desired pinocchio::Data)', ['dcm', 'dcom', 'dfk'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'fx', 'Extract Planned Contact Forces||$\\mathbf{f}_i^{*} = \\mathbf{u}^{*}[3i{:}3i + 3]$', 4, 6.2, '5550', impl='implemented')
    td(D, 'fs', 'fstar', 5, 6.2)
    c(D, 'dmr', 'Compute Desired Momentum Rate||$\\dot{\\mathbf{l}}_G^{*} = m\\mathbf{g} + \\sum_i \\mathbf{f}_i^{*}$\n$\\dot{\\mathbf{k}}_G^{*} = \\sum_i (\\mathbf{p}_i^{*} - \\mathbf{p}_G^{*}) \\times \\mathbf{f}_i^{*}$', 6, 4.6, '5550', impl='implemented')
    dat(D, 'hds', 7, 4.6, 'Desired Momentum Rate', 'Vector (6,)', var='ḣ_G*', math=r'\dot{\mathbf{h}}_G^{*} \in \mathbb{R}^6')
    c(D, 'dja', 'Compute Desired Joint Acceleration||$\\ddot{\\mathbf{q}}_j^{*} \\approx (\\dot{\\mathbf{q}}_j^{*}(t) - \\dot{\\mathbf{q}}_j^{*}(t - \\Delta t))/\\Delta t$', 6, 2.6, '5550', impl='implemented')
    dat(D, 'qdd', 7, 2.6, 'Desired Joint Acceleration', 'Vector (12,)', var='q̈_j*', math=r'\ddot{\mathbf{q}}_j^{*} \in \mathbb{R}^{12}')
    D.g('g_rate', 'Desired Rates', ['fx', 'fs', 'dmr', 'dja'], '5550', extra=(0, 0, 40, 0))
    D.g('g_all', 'Desired Model', ['g_gen', 'qds', 'g_terms', 'AGd', 'pGs', 'Ps', 'g_rate', 'hds', 'qdd', 'xs', 'us', 'model'],
        '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_task', 'Tracking Tasks', 8, 3.6, '5550', h=330)
    e = D.e
    e('x_mpc', 'xs'); e('x_mpc', 'us'); e('x_model', 'model')
    e('xs', 'gq'); e('gq', 'qs'); e('qs', 'pcm'); e('model', 'pcm', entry='B'); e('pcm', 'AG0')
    e('AG0', 'gv'); e('xs', 'gv'); e('us', 'gv'); e('gv', 'qds')
    e('qs', 'dcm'); e('qds', 'dcm'); e('model', 'dcm'); e('dcm', 'AGd')
    e('qs', 'dcom'); e('model', 'dcom'); e('dcom', 'pGs')
    e('qs', 'dfk'); e('qds', 'dfk'); e('model', 'dfk'); e('dfk', 'Ps')
    e('us', 'fx'); e('fx', 'fs')
    e('fs', 'dmr'); e('Ps', 'dmr'); e('pGs', 'dmr'); e('dmr', 'hds')
    e('qds', 'dja'); e('dja', 'qdd')
    e('AGd', 'x_task'); e('Ps', 'x_task'); e('fs', 'x_task'); e('hds', 'x_task'); e('qdd', 'x_task'); e('qds', 'x_task')
    D.priority = {('gq', 'qs'), ('pcm', 'AG0'), ('gv', 'qds'), ('dmr', 'hds')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_meas():
    """Measured Model (WbcConstraints block 1, computeMeasuredModelTerms): the estimated state converted to
    Pinocchio coordinates, then the rigid-body terms on the measured Pinocchio data."""
    D = Diagram('w-meas', 'Measured Model', rowh=80)
    D.colgap = {1: 40, 2: 80}
    ext(D, 'se', 0, 0.5)
    ext(D, 'model', 0, 2.0)
    td(D, 'xr', 'xrbd', 1, 0.5)
    td(D, 'model', 'model', 1, 2.0)
    c(D, 'conv', 'Convert Measured State||$\\mathbf{q} = (\\mathbf{p}_b,\\ \\boldsymbol{\\theta}_b,\\ \\mathbf{q}_j)$, ZYX Euler base\n$\\dot{\\mathbf{q}} = (\\mathbf{v}_b,\\ \\dot{\\boldsymbol{\\theta}}_b,\\ \\dot{\\mathbf{q}}_j)$, $\\dot{\\boldsymbol{\\theta}}_b = \\mathbf{T}^{-1}(\\boldsymbol{\\theta}_b)\\boldsymbol{\\omega}_W$', 2, 0.5, '5550', impl='stub')
    dat(D, 'qv', 3, 0.5, 'Measured Generalized State', 'Vector (18,) ×2', var='q, q̇', math=r'\mathbf{q},\ \dot{\mathbf{q}} \in \mathbb{R}^{18}')
    c(D, 'fk', 'Update Kinematics||pinocchio::forwardKinematics(), computeJointJacobians(),\nupdateFramePlacements()', 4, 1.2, 'lib', impl='running')
    dat(D, 'kin', 5, 1.2, 'Kinematics Data', 'pinocchio::Data (placements, Jacobians)')
    c(D, 'crba', 'Compute Mass Matrix||pinocchio::crba()\n$\\mathbf{M}(\\mathbf{q})$', 6, -0.6, 'lib', impl='running')
    c(D, 'nle', 'Compute Nonlinear Effects||pinocchio::nonLinearEffects()\n$\\mathbf{b}(\\mathbf{q}, \\dot{\\mathbf{q}}) = \\mathbf{C}\\dot{\\mathbf{q}} + \\mathbf{g}$', 6, 0.6, 'lib', impl='running')
    c(D, 'jac', 'Get Foot Jacobians||pinocchio::getFrameJacobian()\n$\\mathbf{J} = [\\mathbf{J}_{FL};\\ \\mathbf{J}_{FR};\\ \\mathbf{J}_{RL};\\ \\mathbf{J}_{RR}]$', 6, 1.8, 'lib', impl='running')
    c(D, 'jd', 'Compute Jacobian Drifts||pinocchio::getFrameJacobianTimeVariation()\n$\\dot{\\mathbf{J}}_i\\dot{\\mathbf{q}}$', 6, 3.0, 'lib', impl='running')
    c(D, 'fm_p', 'Compute Measured Foot Motion||$\\mathbf{p}_i = \\mathrm{translation}({}^{0}\\mathbf{M}_{f_i})$, $\\dot{\\mathbf{p}}_i = \\mathbf{J}_i\\dot{\\mathbf{q}}$', 6, 4.2, 'lib', impl='running')
    D.g('g_rb', 'Rigid-Body Terms (measured pinocchio::Data)', ['fk', 'kin', 'crba', 'nle', 'jac', 'jd', 'fm_p'], 'lib', extra=(0, 0, 40, 0))
    _mterms(D, 7, -0.6)
    D.g('g_all', 'Measured Model', ['conv', 'qv', 'g_rb', 'M', 'b', 'J', 'Jd', 'fm', 'xr', 'model'], '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_con', 'Constraints', 8, 0.9, '5550', h=330)
    D.ext('x_task', 'Tracking Tasks', 8, 3.6, '5550', h=170)
    e = D.e
    e('x_se', 'xr'); e('x_model', 'model')
    e('xr', 'conv'); e('conv', 'qv')
    e('qv', 'fk'); e('model', 'fk'); e('fk', 'kin')
    e('qv', 'crba'); e('kin', 'crba'); e('crba', 'M')
    e('qv', 'nle'); e('nle', 'b')
    e('kin', 'jac'); e('jac', 'J')
    e('kin', 'jd'); e('qv', 'jd', entry='B'); e('jd', 'Jd')
    e('kin', 'fm_p'); e('J', 'fm_p', entry='T'); e('fm_p', 'fm')
    e('M', 'x_con'); e('b', 'x_con'); e('J', 'x_con'); e('Jd', 'x_con'); e('J', 'x_task'); e('Jd', 'x_task'); e('fm', 'x_task')
    D.priority = {('conv', 'qv'), ('fk', 'kin')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_con():
    """Constraints (WbcConstraints blocks 2-7): all hard; the WBC has no soft constraints, the tracking tasks
    play that role. Contact set first, then the equality rows, the friction inequalities and the torque bounds."""
    D = Diagram('w-con', 'Constraints', rowh=80)
    D.colgap = {1: 40, 2: 80, 6: 80}
    D.ext('x_mod', 'Model Evaluation', 0, 1.5, '5550', h=250)
    ext(D, 'mpc', 0, 4.4)
    ext(D, 'se', 0, 5.4)
    ext(D, 'terr', 0, 6.6, suffix='')
    ext(D, 'cfg', 0, 7.8)
    _mterms(D, 1, 0.0, fm=False)
    td(D, 'mode', 'modestar', 1, 4.4)
    td(D, 'cm', 'cmeas', 1, 5.4)
    td(D, 'cgc', 'cgeo_c', 1, 6.6)
    dat(D, 'lim', 1, 7.8, 'Limits & Friction', 'torque limits 23.7 / 23.7 / 35.5 N·m, μ', var='τ_max, μ', status='verified')
    c(D, 'cset', 'Determine Active Contact Set||$c_i$ from the planned mode', 2, 4.9, '5550', impl='stub')
    dat(D, 'cs', 3, 4.9, 'Active Contact Set', 'Boolean array (4,)', var='c_i', math=r'\mathbf{c} \in \{0, 1\}^4')
    c(D, 'pyr', 'Build Friction Pyramid||$\\tilde{\\mu} = \\mu/\\sqrt{2}$; faces $\\pm t_1$, $\\pm t_2$, $f_n \\geq 0$', 2, 7.2, '5550', impl='implemented')
    dat(D, 'Dp', 3, 7.2, 'Friction Pyramid', 'Matrix (5, 3)', var='D', math=r'\mathbf{D} \in \mathbb{R}^{5 \times 3}')
    D.g('g_pre', 'Contact Set & Pyramid', ['cset', 'cs', 'pyr', 'Dp'], '5550', extra=(0, 0, 40, 0))
    c(D, 'k_eom', 'Constrain Floating-Base Dynamics||$\\mathbf{M}\\dot{\\mathbf{v}} + \\mathbf{b} = \\mathbf{S}^{\\top}\\boldsymbol{\\tau} + \\mathbf{J}^{\\top}\\mathbf{f}$ (18 rows)', 4, 0.5, '5550', impl='implemented')
    c(D, 'k_st', 'Constrain Stance Acceleration||$\\mathbf{J}_i\\dot{\\mathbf{v}} = -\\dot{\\mathbf{J}}_i\\mathbf{v}$, $c_i = 1$', 4, 2.0, '5550', impl='implemented')
    c(D, 'k_sw', 'Constrain Swing Force to Zero||$\\mathbf{f}_i = \\mathbf{0}$, $c_i = 0$', 4, 3.5, '5550', impl='implemented')
    dat(D, 'eq', 5, 2.0, 'Equality Constraints', 'std::vector<Task>, 30 rows', var='A_eq z = b_eq', math=r'\mathbf{A}_{\mathrm{eq}} \in \mathbb{R}^{30 \times 42}', w=300)
    D.g('g_eq', 'Equalities', ['k_eom', 'k_st', 'k_sw'], '5550', extra=(0, 0, 40, 0))
    c(D, 'k_fr', 'Constrain Friction Pyramid||$\\mathbf{D}\\,\\mathbf{R}_{WC,i}^{\\top}\\mathbf{f}_i \\leq \\mathbf{0}$, $c_i = 1$', 4, 6.0, 'tent', impl='implemented')
    dat(D, 'iq', 5, 6.0, 'Inequality Constraints', 'std::vector<InequalityTask>, 5 N_st rows', var='A_in z ≤ b_in',
        math=r'\mathbf{A}_{\mathrm{in}} \in \mathbb{R}^{5 N_{\mathrm{st}} \times 42}', w=300)
    c(D, 'k_tl', 'Bound Joint Torques||$-\\boldsymbol{\\tau}_{\\max} \\leq \\mathbf{z}[30{:}42] \\leq \\boldsymbol{\\tau}_{\\max}$', 4, 7.8, '5550', impl='implemented')
    dat(D, 'bd', 5, 7.8, 'Variable Bounds', 'VariableBounds, Vector (42,) ×2', var='l, u', math=r'\mathbf{l},\ \mathbf{u} \in \mathbb{R}^{42}', w=300)
    D.g('g_in', 'Inequalities & Bounds', ['k_fr', 'k_tl'], '5550', extra=(0, 0, 40, 0))
    D.g('g_all', 'Constraints (all hard)', ['g_pre', 'g_eq', 'g_in', 'eq', 'iq', 'bd', 'M', 'b', 'J', 'Jd', 'mode', 'cm', 'cgc', 'lim'], '5550',
        pad=20, extra=(0, 40, 40, 40))
    D.ext('x_qpa', 'QP Assembly', 6, 4.0, '5550', h=330)
    e = D.e
    e('x_mod', 'M'); e('x_mod', 'b'); e('x_mod', 'J'); e('x_mod', 'Jd')
    e('x_mpc', 'mode'); e('x_se', 'cm'); e('x_terr', 'cgc'); e('x_cfg', 'lim')
    e('mode', 'cset'); e('cm', 'cset'); e('cset', 'cs')
    e('lim', 'pyr'); e('pyr', 'Dp')
    e('M', 'k_eom'); e('b', 'k_eom'); e('J', 'k_eom')
    e('J', 'k_st'); e('Jd', 'k_st'); e('cs', 'k_st')
    e('cs', 'k_sw')
    e('k_eom', 'eq'); e('k_st', 'eq'); e('k_sw', 'eq')
    e('Dp', 'k_fr'); e('cgc', 'k_fr'); e('cs', 'k_fr'); e('k_fr', 'iq')
    e('lim', 'k_tl'); e('k_tl', 'bd')
    e('eq', 'x_qpa'); e('iq', 'x_qpa'); e('bd', 'x_qpa')
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_task():
    """Tracking Tasks (WbcCost blocks 6-11): the soft side of the WBC. Each task is a least-squares row block
    A_r z ≈ b_r; weighting scales the rows by √w_r."""
    D = Diagram('w-task', 'Tracking Tasks', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_mod', 'Model Evaluation', 0, 2.6, '5550', h=500)
    ext(D, 'mpc', 0, 6.4)
    ext(D, 'cfg', 0, 7.4)
    dat(D, 'AGd', 1, 0.0, 'Desired Centroidal Map', 'Matrix (6, 18) ×2', var='A_G, Ȧ_G', math=r'\mathbf{A}_G,\ \dot{\mathbf{A}}_G \in \mathbb{R}^{6 \times 18}')
    dat(D, 'hds', 1, 1.0, 'Desired Momentum Rate', 'Vector (6,)', var='ḣ_G*', math=r'\dot{\mathbf{h}}_G^{*} \in \mathbb{R}^6')
    dat(D, 'qdd', 1, 2.0, 'Desired Joint Acceleration', 'Vector (12,)', var='q̈_j*', math=r'\ddot{\mathbf{q}}_j^{*} \in \mathbb{R}^{12}')
    td(D, 'Ps', 'Pstar', 1, 3.0)
    dat(D, 'fm', 1, 4.0, 'Measured Foot Motion', 'Matrix (3, 4) ×2, world frame', var='p_i, ṗ_i', math=r'\mathbf{P},\ \dot{\mathbf{P}} \in \mathbb{R}^{3 \times 4}')
    td(D, 'J', 'Jf', 1, 5.0)
    td(D, 'fs', 'fstar', 1, 5.8)
    td(D, 'mode', 'modestar', 1, 6.6)
    dat(D, 'wcfg', 1, 7.4, 'Task Weights & Gains', 'weights; swing PD gains', var='w_r, K_p, K_d', status='verified')
    c(D, 'dba', 'Compute Desired Base Acceleration||$\\dot{\\mathbf{v}}_b^{*} = \\mathbf{A}_b^{-1}(\\dot{\\mathbf{h}}_G^{*} - \\dot{\\mathbf{A}}_G\\dot{\\mathbf{q}}^{*} - \\mathbf{A}_j\\ddot{\\mathbf{q}}_j^{*})$', 2, 1.0, '5550', impl='implemented')
    td(D, 'vdb', 'vdbs', 3, 1.0)
    c(D, 't_b', 'Build Base Acceleration Task||$[\\mathbf{I}_6\\ \\ \\mathbf{0}]\\,\\mathbf{z} \\approx \\dot{\\mathbf{v}}_b^{*}$ (6 rows)', 4, 1.0, '5550', impl='implemented')
    c(D, 'cpd', 'Compute Swing Foot Acceleration Command||$\\mathbf{a}_i = \\mathbf{K}_p(\\mathbf{p}_i^{*} - \\mathbf{p}_i) + \\mathbf{K}_d(\\dot{\\mathbf{p}}_i^{*} - \\dot{\\mathbf{p}}_i)$', 2, 3.5, '5550', impl='implemented')
    dat(D, 'acmd', 3, 3.5, 'Swing Command Accelerations', 'Vector (3,) per swing foot', var='a_i', math=r'\mathbf{a}_i \in \mathbb{R}^3')
    c(D, 't_sw', 'Build Swing Foot Task||$\\mathbf{J}_i\\dot{\\mathbf{v}} \\approx \\mathbf{a}_i - \\dot{\\mathbf{J}}_i\\mathbf{v}$, $c_i = 0$', 4, 3.5, '5550', impl='implemented')
    c(D, 't_f', 'Build Contact Force Task||$[\\mathbf{0}\\ \\ \\mathbf{I}_{12}\\ \\ \\mathbf{0}]\\,\\mathbf{z} \\approx \\mathbf{f}^{*}$', 4, 5.8, '5550', impl='implemented')
    dat(D, 'tb', 5, 1.0, 'Base Task', 'Task (6, 42)', var='A_b, b_b')
    dat(D, 'tsw', 5, 3.5, 'Swing Task', 'Task (3 N_sw, 42)', var='A_sw, b_sw')
    dat(D, 'tf', 5, 5.8, 'Force Task', 'Task (12, 42)', var='A_f, b_f')
    D.g('g_t', 'Tasks', ['dba', 'vdb', 't_b', 'cpd', 'acmd', 't_sw', 't_f', 'tb', 'tsw', 'tf'], '5550', extra=(0, 0, 40, 0))
    c(D, 'wt', 'Weight Tasks||$\\mathbf{A}_r \\leftarrow \\sqrt{w_r}\\,\\mathbf{A}_r$, $\\mathbf{b}_r \\leftarrow \\sqrt{w_r}\\,\\mathbf{b}_r$', 6, 3.5, '5550', impl='implemented')
    td(D, 'wtl', 'wtasks', 7, 3.5)
    D.g('g_w', 'Task Weighting', ['wt'], '5550')
    D.g('g_all', 'Tracking Tasks (soft: weighted least squares)', ['g_t', 'g_w', 'wtl', 'AGd', 'hds', 'qdd', 'Ps', 'fm', 'J', 'fs', 'mode', 'wcfg'],
        '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_qpa', 'QP Assembly', 8, 3.5, '5550')
    e = D.e
    for k in ('AGd', 'hds', 'qdd', 'Ps', 'fm', 'J', 'fs'):
        e('x_mod', k)
    e('x_mpc', 'mode'); e('x_cfg', 'wcfg')
    e('AGd', 'dba'); e('hds', 'dba'); e('qdd', 'dba'); e('dba', 'vdb'); e('vdb', 't_b'); e('t_b', 'tb')
    e('Ps', 'cpd'); e('fm', 'cpd'); e('wcfg', 'cpd', entry='B'); e('cpd', 'acmd')
    e('acmd', 't_sw'); e('J', 't_sw'); e('mode', 't_sw', entry='B'); e('t_sw', 'tsw')
    e('fs', 't_f'); e('t_f', 'tf')
    e('tb', 'wt'); e('tsw', 'wt'); e('tf', 'wt'); e('wcfg', 'wt', entry='B'); e('wt', 'wtl'); e('wtl', 'x_qpa')
    D.priority = {('dba', 'vdb'), ('vdb', 't_b'), ('wt', 'wtl')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_qpa():
    """QP Assembly (WbcQpAssembly blocks 1-5): stacked task rows → Hessian and gradient; constraint rows and
    bounds; row-major arrays for qpOASES."""
    D = Diagram('w-qpa', 'QP Assembly', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_task', 'Tracking Tasks', 0, 0.5, '5550')
    D.ext('x_con', 'Constraints', 0, 3.0, '5550', h=250)
    td(D, 'wtl', 'wtasks', 1, 0.5)
    dat(D, 'eq', 1, 2.0, 'Equality Constraints', 'std::vector<Task>, 30 rows', var='A_eq z = b_eq', math=r'\mathbf{A}_{\mathrm{eq}} \in \mathbb{R}^{30 \times 42}')
    dat(D, 'iq', 1, 3.0, 'Inequality Constraints', 'std::vector<InequalityTask>, 5 N_st rows', var='A_in z ≤ b_in',
        math=r'\mathbf{A}_{\mathrm{in}} \in \mathbb{R}^{5 N_{\mathrm{st}} \times 42}')
    dat(D, 'bd', 1, 4.0, 'Variable Bounds', 'VariableBounds, Vector (42,) ×2', var='l, u', math=r'\mathbf{l},\ \mathbf{u} \in \mathbb{R}^{42}')
    c(D, 'stk', 'Stack Weighted Tasks||$\\mathbf{A}_w = [\\mathbf{A}_r],\\ \\mathbf{b}_w = [\\mathbf{b}_r]$', 2, 0.5, '5550', impl='implemented')
    dat(D, 'Aw', 3, 0.5, 'Stacked Task', 'Task (n_t, 42)', var='A_w, b_w', math=r'\mathbf{A}_w \in \mathbb{R}^{n_t \times 42}')
    c(D, 'hg', 'Compute QP Hessian||$\\mathbf{H} = \\mathbf{A}_w^{\\top}\\mathbf{A}_w\\ (+\\ \\epsilon\\mathbf{I}$, REVIEW$)$', 4, 0.0, '5550', impl='stub')
    dat(D, 'H', 5, 0.0, 'QP Hessian', 'Matrix (42, 42)', var='H', math=r'\mathbf{H} \in \mathbb{R}^{42 \times 42}')
    c(D, 'grd', 'Compute QP Gradient||$\\mathbf{g} = -\\mathbf{A}_w^{\\top}\\mathbf{b}_w$', 4, 1.2, '5550', impl='implemented')
    dat(D, 'g', 5, 1.2, 'QP Gradient', 'Vector (42,)', var='g', math=r'\mathbf{g} \in \mathbb{R}^{42}')
    D.g('g_cost', 'QP Cost', ['stk', 'Aw', 'hg', 'H', 'grd'], '5550', extra=(0, 0, 40, 0))
    c(D, 'rows', 'Build Constraint Rows||$[\\mathbf{b}_{\\mathrm{eq}};\\ -\\infty] \\leq [\\mathbf{A}_{\\mathrm{eq}};\\ \\mathbf{A}_{\\mathrm{in}}]\\,\\mathbf{z} \\leq [\\mathbf{b}_{\\mathrm{eq}};\\ \\mathbf{b}_{\\mathrm{in}}]$', 2, 2.5, '5550', impl='implemented')
    dat(D, 'cr', 3, 2.5, 'Constraint Rows', 'ConstraintRows: Matrix (30 + 5 N_st, 42) + Vector ×2', var='A, l_A, u_A')
    D.g('g_rows', 'QP Constraints', ['rows'], '5550', extra=(0, 0, 40, 0))
    c(D, 'rm', 'Convert to Row-Major Arrays||$\\mathbf{H}$, $\\mathbf{A}$ row-major', 6, 1.6, '5550', impl='implemented')
    td(D, 'qp', 'qpwbc', 7, 1.6)
    D.g('g_all', 'QP Assembly', ['g_cost', 'g', 'g_rows', 'cr', 'rm', 'qp', 'wtl', 'eq', 'iq', 'bd'], '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_tx', 'QP Solve & Torque Extraction', 8, 1.6, '5550', h=170)
    e = D.e
    e('x_task', 'wtl'); e('x_con', 'eq'); e('x_con', 'iq'); e('x_con', 'bd')
    e('wtl', 'stk'); e('stk', 'Aw'); e('Aw', 'hg'); e('Aw', 'grd'); e('hg', 'H'); e('grd', 'g')
    e('eq', 'rows'); e('iq', 'rows'); e('rows', 'cr')
    e('H', 'rm'); e('cr', 'rm'); e('g', 'rm'); e('bd', 'rm', entry='B'); e('rm', 'qp'); e('qp', 'x_tx')
    D.priority = {('stk', 'Aw'), ('rm', 'qp')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_tx():
    """QP Solve & Torque Extraction (WbcQpAssembly blocks 6-8): one qpOASES solve (its own sub-diagram), the
    validity check against the constraint rows, and the torque slice of z*."""
    D = Diagram('w-tx', 'QP Solve & Torque Extraction', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_qpa', 'QP Assembly', 0, 1.0, '5550', h=170)
    td(D, 'qp', 'qpwbc', 1, 0.5)
    dat(D, 'cr', 1, 1.5, 'Constraint Rows', 'ConstraintRows: Matrix (30 + 5 N_st, 42) + Vector ×2', var='A, l_A, u_A')
    c(D, 'qpo', 'Solve Weighted QP (qpOASES)||$\\min \\frac{1}{2}\\mathbf{z}^{\\top}\\mathbf{H}\\mathbf{z} + \\mathbf{g}^{\\top}\\mathbf{z}$', 2, 0.5, 'lib', impl='stub')
    td(D, 'zs', 'zstar', 3, 0.0)
    dat(D, 'st', 3, 1.0, 'Solver Status', 'qpOASES simple status (0 = solved)', status='verified')
    c(D, 'val', 'Check QP Solution||$\\|\\mathbf{A}_{\\mathrm{eq}}\\mathbf{z}^{*} - \\mathbf{b}_{\\mathrm{eq}}\\|_\\infty \\leq \\epsilon_{\\mathrm{eq}}$\n$\\max(\\mathbf{A}_{\\mathrm{in}}\\mathbf{z}^{*} - \\mathbf{b}_{\\mathrm{in}}) \\leq \\epsilon_{\\mathrm{in}}$', 4, 1.2, '5550', impl='stub')
    dat(D, 'vf', 5, 1.2, 'Solution Validity', 'Boolean')
    c(D, 'tx', 'Get Feedforward Torques||$\\boldsymbol{\\tau}_{\\mathrm{ff}} = \\mathbf{z}^{*}[30{:}42]$', 6, 0.4, '5550', impl='implemented')
    td(D, 'tau', 'tauff', 7, 0.4)
    D.g('g_all', 'QP Solve & Torque Extraction', ['qpo', 'zs', 'st', 'val', 'vf', 'tx', 'tau', 'qp', 'cr'], '5550', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_exe', 'Execution Interface', 8, 0.4, 'lib')
    e = D.e
    e('x_qpa', 'qp'); e('x_qpa', 'cr')
    e('qp', 'qpo'); e('qpo', 'zs'); e('qpo', 'st')
    e('zs', 'val'); e('st', 'val'); e('cr', 'val'); e('val', 'vf')
    e('zs', 'tx'); e('vf', 'tx'); e('tx', 'tau'); e('tau', 'x_exe')
    D.priority = {('qpo', 'zs'), ('tx', 'tau')}
    return D, FOLDER, 'x'


# =====================================================================
def wbcs_qpoases():
    """qpOASES (REVIEW): the online active-set method of QProblem::init on a cold start (Ferreau et al. 2014),
    from the method description, not traced line by line through the library."""
    D = Diagram('w-qpo', 'qpOASES', rowh=80)
    D.colgap = {1: 40, 2: 80}
    D.ext('x_qpa', 'QP Assembly', 0, 1.0, '5550', h=170)
    td(D, 'qp', 'qpwbc', 1, 1.0)
    c(D, 'opt', 'Apply MPC Options||qpOASES::Options::setToMPC()', 2, 1.0, 'lib', impl='running')
    dat(D, 'ws0', 3, 1.0, 'Initial Working Set', 'bounds and constraints: active / inactive', var='W_0')
    c(D, 'hom', 'Set Up Homotopy||$\\mathbf{g}(\\tau),\\ \\mathbf{l}(\\tau),\\ \\mathbf{u}(\\tau)$, $\\tau \\in [0, 1]$', 4, 1.0, 'lib', impl='running')
    dat(D, 'hp', 5, 1.0, 'Homotopy State', 'z, multipliers, τ, factorizations', var='z(τ), y(τ), τ')
    D.g('g_init', 'Cold Start', ['opt', 'ws0', 'hom'], 'lib', extra=(0, 0, 40, 0))
    c(D, 'kkt', 'Solve KKT System on the Working Set||$(\\Delta\\mathbf{z},\\ \\Delta\\mathbf{y})$', 2, 3.2, 'lib', impl='running')
    dat(D, 'dir', 3, 3.2, 'Homotopy Direction', 'Δz, Δy', var='Δz, Δy')
    c(D, 'rt', 'Ratio Test||$\\Delta\\tau = $ largest step before a block', 4, 3.2, 'lib', impl='running')
    dat(D, 'blk', 5, 3.2, 'Step & Blocking Index', 'Δτ, index', var='Δτ')
    c(D, 'upd', 'Update Working Set||$\\mathcal{W} \\leftarrow \\mathcal{W} \\cup \\{i\\}$ or $\\mathcal{W} - \\{i\\}$\n$\\tau \\leftarrow \\tau + \\Delta\\tau$', 6, 3.2, 'lib', impl='running')
    D.g('g_it', 'Active-Set Iterations (at most nWSR)', ['kkt', 'dir', 'rt', 'blk', 'upd'], 'lib', extra=(0, 0, 40, 30))
    c(D, 'out', 'Return Solution||qpOASES::QProblem::getPrimalSolution()\n$\\tau = 1$', 8, 2.1, 'lib', impl='running')
    td(D, 'zs', 'zstar', 9, 2.1)
    D.g('g_all', 'qpOASES QProblem::init() (REVIEW)', ['g_init', 'hp', 'g_it', 'out', 'zs', 'qp'], 'lib', pad=20, extra=(0, 40, 40, 40))
    D.ext('x_val', 'Check QP Solution', 10, 2.1, '5550')
    e = D.e
    e('x_qpa', 'qp'); e('qp', 'opt'); e('opt', 'ws0'); e('ws0', 'hom'); e('qp', 'hom', entry='T'); e('hom', 'hp')
    e('hp', 'kkt'); e('kkt', 'dir'); e('dir', 'rt'); e('rt', 'blk'); e('blk', 'upd'); e('upd', 'hp', entry='B')
    e('hp', 'out'); e('out', 'zs'); e('zs', 'x_val')
    D.priority = {('kkt', 'dir'), ('rt', 'blk'), ('out', 'zs')}
    return D, FOLDER, 'x'


TREE = [
    ('wbcs', wbcs, 'wbc', 'Five-Part Split', 'alt'),
    ('wbcs_model', wbcs_model, 'wbcs', 'Model Evaluation', 'sub'),
    ('wbcs_des', wbcs_des, 'wbcs_model', 'Desired Model', 'sub'),
    ('wbcs_meas', wbcs_meas, 'wbcs_model', 'Measured Model', 'sub'),
    ('wbcs_con', wbcs_con, 'wbcs', 'Constraints', 'sub'),
    ('wbcs_task', wbcs_task, 'wbcs', 'Tracking Tasks', 'sub'),
    ('wbcs_qpa', wbcs_qpa, 'wbcs', 'QP Assembly', 'sub'),
    ('wbcs_tx', wbcs_tx, 'wbcs', 'QP Solve & Torque Extraction', 'sub'),
    ('wbcs_qpoases', wbcs_qpoases, 'wbcs_tx', 'qpOASES', 'sub'),
]
