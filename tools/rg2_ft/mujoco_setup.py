"""Apply asset-authored tuning to MuJoCo-generated loop constraints.

Newton 1.5 synthesizes two CONNECT equalities for an excluded revolute but does
not forward solref/solimp to them. The asset stores these settings in customData
rather than applying MjcEqualityConnectAPI (which would change the hinge type).
Call once after Isaac initializes its Newton stage and before the first step.
No simulator packages or joint coordinates are modified.
"""
import numpy as np


def configure_loop_constraints(newton_stage, usd_stage, root):
    ns = newton_stage
    solver = ns.solver
    settings = usd_stage.GetPrimAtPath(root).GetCustomDataByKey('rg2ft:loopSolver')
    if not settings:
        raise RuntimeError('Missing RG2-FT loop solver settings')
    solref = np.asarray(settings['solref'], dtype=np.float64)
    solimp = np.asarray(settings['solimp'], dtype=np.float64)
    mapping = solver.mjc_eq_to_newton_jnt.numpy()[0]
    rows = [i for i,j in enumerate(mapping) if j >= 0 and
            ns.builder.joint_label[j].startswith(root+'/Physics/') and
            ns.builder.joint_label[j].endswith('inner_finger_tip_joint')]
    if len(rows) != 4:
        raise RuntimeError(f'Expected four generated CONNECT rows for two hinges, got {rows}')
    solver.mj_model.eq_solref[rows] = solref
    solver.mj_model.eq_solimp[rows] = solimp
    if getattr(solver, 'mjw_model', None) is not None:
        for name, values in [('eq_solref',solref),('eq_solimp',solimp)]:
            buf = getattr(solver.mjw_model,name)
            array = buf.numpy()
            array[:,rows] = values
            buf.assign(array)
    return {'generated_connect_rows':rows,'solref':solref.tolist(),'solimp':solimp.tolist()}
