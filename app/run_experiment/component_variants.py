"""Independent component controls applied only to a copied estimator source tree.

``instrument(project_copy)`` inserts default-on AUDIT controls into that copy.
The existing FUSION_* switches retain their historical meanings. In particular,
NoDynamicNoise keeps learning and normalization active; it does not use the
older, coupled FUSION_ADAPTIVE_NOISE=0 control.
"""
from collections import OrderedDict
from pathlib import Path


VARIANTS = OrderedDict([
    ('Full', {}),
    ('NoStartupBias', {'AUDIT_STARTUP_BIAS': 0}),
    ('NoRestBias', {'AUDIT_REST_BIAS': 0}),
    ('NoGravityBias', {'AUDIT_GRAVITY_BIAS': 0}),
    ('NoHeadingBias', {'AUDIT_HEADING_BIAS': 0}),
    ('NoBias', {'FUSION_ESTIMATE_BIAS': 0}),
    ('NoMotionBias', {'FUSION_MOTION_BIAS': 0}),
    ('NoBiasDiffusion', {'AUDIT_BIAS_DIFFUSION': 0}),
    ('NoGyroLearning', {'AUDIT_GYRO_LEARNING': 0}),
    ('NoAccelLearning', {'AUDIT_ACCEL_LEARNING': 0}),
    ('NoMagLearning', {'AUDIT_MAG_LEARNING': 0}),
    ('NoNoiseLearning', {'FUSION_LEARN_NOISE': 0}),
    ('NoAccelInflation', {'AUDIT_ACCEL_INFLATION': 0}),
    ('NoMagWeightScaling', {'AUDIT_MAG_WEIGHT_SCALING': 0}),
    ('NoDynamicNoise', {'AUDIT_ACCEL_INFLATION': 0,
                        'AUDIT_MAG_WEIGHT_SCALING': 0, 'FUSION_LEARN_NOISE': 1}),
    ('NoGravityLowpass', {'AUDIT_GRAVITY_LOWPASS': 0}),
    ('NoHeadingTiltMargin', {'AUDIT_HEADING_TILT_MARGIN': 0}),
    ('NoMagRejection', {'AUDIT_MAG_REJECTION': 0}),
    ('NoMagRecovery', {'AUDIT_MAG_RECOVERY': 0}),
    ('NoMagReferenceTracking', {'AUDIT_MAG_REFERENCE_TRACKING': 0}),
    ('NoMagReacquisition', {'AUDIT_MAG_REACQUISITION': 0}),
    ('NoMagShapeLowpass', {'AUDIT_MAG_SHAPE_LOWPASS': 0}),
    ('NoMotionKF', {'AUDIT_MOTION_KF': 0}),
    ('NoMotionNoiseSharing', {'AUDIT_MOTION_NOISE_SHARING': 0}),
    ('NoMotionMagCorrection', {'AUDIT_MOTION_MAG_CORRECTION': 0}),
    ('NoMotionNormCorrection', {'AUDIT_MOTION_NORM_CORRECTION': 0}),
    ('NoMotionCovarianceSync', {'AUDIT_MOTION_COVARIANCE_SYNC': 0}),
    ('NoMotionCompensation', {'AUDIT_MOTION_COMPENSATION': 0}),
    ('NoDuplicateR', {'AUDIT_DUPLICATE_R': 0}),
    ('NoLegacyDipSync', {'AUDIT_LEGACY_DIP_SYNC': 0}),
    ('NoInitialHeading', {'AUDIT_INITIAL_HEADING': 0}),
    ('NoHeadingCorrection', {'AUDIT_HEADING_CORRECTION': 0}),
    ('NoGravityCorrection', {'AUDIT_GRAVITY_CORRECTION': 0}),
    ('NoMagModelVariance', {'AUDIT_MAG_MODEL_VARIANCE': 0}),
])

DESCRIPTIONS = {
    'Full': 'Complete copied estimator with every AUDIT component enabled.',
    'NoStartupBias': 'Skip the qualified startup bias estimate; keep bias prior, rest updates and motion bias updates.',
    'NoRestBias': 'Skip direct rest gyro-bias observations; keep rest detection and stationary noise learning.',
    'NoGravityBias': 'Zero gravity-to-bias gain only; retain geometric gravity attitude correction.',
    'NoHeadingBias': 'Zero heading-to-bias gain only; retain world-Z heading attitude correction.',
    'NoBias': 'Existing bias-off control: zero nominal bias and its covariance/process noise; disable all bias estimates.',
    'NoMotionBias': 'Existing control that zeros gravity/heading bias gains while retaining startup and rest bias updates.',
    'NoBiasDiffusion': 'Set the bias process-noise block Q_bb to zero; retain initial bias covariance and finite rest-observation variance.',
    'NoGyroLearning': 'Freeze learned gyro sample variances; retain other learning, qualification and covariance scaling.',
    'NoAccelLearning': 'Freeze learned accelerometer variances; retain other learning and dynamic inflation.',
    'NoMagLearning': 'Freeze learned normalized magnetic variances; retain reference tracking and rejection.',
    'NoNoiseLearning': 'Existing control freezing all learned sensor variances; retain dynamic covariance inflation.',
    'NoAccelInflation': 'Drop residual/movement additions from raw and filtered acceleration covariance; retain normalization factors.',
    'NoMagWeightScaling': 'Do not divide positive magnetic covariance by rejection weight; retain zero-weight rejection.',
    'NoDynamicNoise': 'Disable acceleration residual/movement inflation and positive magnetic-weight covariance scaling; keep learning and normalization.',
    'NoGravityLowpass': 'Use normalized raw acceleration instead of the gyro-frame gravity low-pass observation.',
    'NoHeadingTiltMargin': 'Remove only the tilt-covariance contribution to heading measurement variance.',
    'NoMagRejection': 'Use weight one for heading after reference acquisition, preserving final magnetic validity/age/gravity guards and all reference flags.',
    'NoMagRecovery': 'Keep disturbed magnetic heading weight zero even after the long-rejection recovery interval.',
    'NoMagReferenceTracking': 'Freeze continuous updates to the accepted norm/dip reference; keep initial acquisition, candidate tracking and reacquisition.',
    'NoMagReacquisition': 'Disable replacement of the accepted magnetic reference by a qualified new-field candidate; retain initial acquisition and continuous tracking.',
    'NoMagShapeLowpass': 'Use current norm/dip instead of their magnetic-shape low-pass output; retain qualification and validity guards.',
    'NoMotionKF': 'Skip the established motion estimator prediction/correction block; retain startup/readiness and output norm validation.',
    'NoMotionNoiseSharing': 'Keep standalone motion-estimator variances instead of copying learned sensor variances into it.',
    'NoMotionMagCorrection': 'Skip the auxiliary motion estimator magnetic inclination correction only.',
    'NoMotionNormCorrection': 'Skip the auxiliary motion estimator unit-norm pseudo-measurement; retain final vector normalization and validity guard.',
    'NoMotionCovarianceSync': 'Do not replace the auxiliary motion covariance with projected final attitude covariance; retain gravity and linear-state synchronization.',
    'NoMotionCompensation': 'Force the compensation decision false; retain motion estimator startup/readiness and all subsequent output synchronization.',
    'NoDuplicateR': 'Skip R-matrix initialization/assignments in update_filter_noise that are repeated before use by prepare_gravity_observation.',
    'NoLegacyDipSync': 'Skip only magnetic dip/horizontal-magnitude updates of legacy m_ref; retain motion-estimator field reference synchronization.',
    'NoInitialHeading': 'Skip the initial magnetic yaw anchor; retain gravity attitude initialization and subsequent heading corrections.',
    'NoHeadingCorrection': 'Skip subsequent magnetic heading updates; retain initial heading, magnetic qualification and reference processing.',
    'NoGravityCorrection': 'Skip gravity attitude/bias measurement updates; retain gravity observation generation and other updates.',
    'NoMagModelVariance': 'Remove the additive magnetic model variance; retain sensor variance, weight handling and heading variance floor.',
}


def _replace(source, before, after, label):
    count = source.count(before)
    if count != 1:
        raise AssertionError(f'{label}: expected one exact source anchor, found {count}')
    return source.replace(before, after, 1)


def instrument(root):
    """Insert controls in a copied project root; reject original src/symlinks.

    All anchors are checked in memory before any file is written. Source changes
    intentionally fail loudly instead of silently producing a partial ablation.
    Calling this twice on an already instrumented copy is an error.
    """
    root = Path(root).resolve()
    original_src = Path(__file__).resolve().parents[2] / 'src'
    paths = {name: root / 'src/core' / name for name in
             ['filter.h', 'Eskf.c', 'adaptive_noise.c', 'motion_accel.c']}
    for path in paths.values():
        resolved = path.resolve()
        if resolved == original_src.resolve() or original_src.resolve() in resolved.parents:
            raise ValueError('Component instrumentation requires a copied source tree, never workspace src')
        if root not in resolved.parents:
            raise ValueError(f'Copied source path escapes its project root: {path}')
    sources = {name: path.read_text() for name, path in paths.items()}
    if 'AUDIT_STARTUP_BIAS' in sources['filter.h']:
        raise ValueError('Source copy is already component-instrumented')

    controls = sorted({key for defines in VARIANTS.values() for key in defines
                       if key.startswith('AUDIT_')})
    defaults = '\n'.join(f'#ifndef {key}\n#define {key} 1\n#endif' for key in controls)
    h = sources['filter.h']
    anchor = '#ifndef FUSION_LEARN_NOISE\n#define FUSION_LEARN_NOISE FUSION_ADAPTIVE_NOISE\n#endif'
    h = _replace(h, anchor, anchor + '\n\n/* Copied-tree component audit controls; complete estimator by default. */\n' + defaults,
                 'default-on audit controls')

    e = sources['Eskf.c']
    replacements = [
        ('if (filtered_tilt && !(FUSION_ESTIMATE_BIAS && FUSION_MOTION_BIAS)) {',
         'if (filtered_tilt && !(FUSION_ESTIMATE_BIAS && FUSION_MOTION_BIAS && AUDIT_GRAVITY_BIAS)) {',
         'gravity bias gain construction'),
        ('if (!FUSION_MOTION_BIAS)\n            for (int i=3;i<6;++i) K[i]=0;',
         'if (!FUSION_MOTION_BIAS || !AUDIT_HEADING_BIAS)\n            for (int i=3;i<6;++i) K[i]=0;',
         'heading bias gain'),
        ('if (!FUSION_ESTIMATE_BIAS || (!allow_bias_correction && !FUSION_MOTION_BIAS))',
         'if (!FUSION_ESTIMATE_BIAS || (!allow_bias_correction && (!FUSION_MOTION_BIAS || !AUDIT_GRAVITY_BIAS)))',
         'gravity bias gain mask'),
        ('    zeros(filter->R_acc,9);\n    zeros(filter->R_mag,9);\n    zeros(filter->R_fus,36);\n    for (int i=0; i<3; ++i) {\n        /* Sample gyro variance',
         '    if (AUDIT_DUPLICATE_R) {\n        zeros(filter->R_acc,9);\n        zeros(filter->R_mag,9);\n        zeros(filter->R_fus,36);\n    }\n    for (int i=0; i<3; ++i) {\n        /* Sample gyro variance',
         'duplicate R clear'),
        ('FUSION_ESTIMATE_BIAS ? filter->noise.bias_process_variance : 0;',
         '(FUSION_ESTIMATE_BIAS && AUDIT_BIAS_DIFFUSION) ? filter->noise.bias_process_variance : 0;',
         'bias diffusion'),
        ('        filter->R_acc[3*i+i]        = filter->noise.accel_r[i];\n        filter->R_mag[3*i+i]        = filter->noise.mag_r[i];\n        filter->R_fus[6*i+i]        = filter->noise.accel_r[i];\n        filter->R_fus[6*(i+3)+i+3]  = filter->noise.mag_r[i];',
         '        if (AUDIT_DUPLICATE_R) {\n            filter->R_acc[3*i+i]        = filter->noise.accel_r[i];\n            filter->R_mag[3*i+i]        = filter->noise.mag_r[i];\n            filter->R_fus[6*i+i]        = filter->noise.accel_r[i];\n            filter->R_fus[6*(i+3)+i+3]  = filter->noise.mag_r[i];\n        }',
         'duplicate R assignments'),
        ('if (SHARE_MOTION_NOISE) {', 'if (SHARE_MOTION_NOISE && AUDIT_MOTION_NOISE_SHARING) {',
         'motion noise sharing'),
        ('        /* Keep the EKF\'s magnetic dip consistent with the accepted reference.',
         '        if (AUDIT_LEGACY_DIP_SYNC) {\n        /* Keep the EKF\'s magnetic dip consistent with the accepted reference.',
         'legacy dip sync open'),
        ('        filter->m_ref[2] = filter->a_ref[2]*filter->motion_accel.inclination;',
         '        filter->m_ref[2] = filter->a_ref[2]*filter->motion_accel.inclination;\n        }',
         'legacy dip sync close'),
        ('        if (filter->options.dof==FUSION_DOF_9 && filter->mag_sample_fresh &&\n            sample->mag_norm>1e-8f) {',
         '        if (AUDIT_INITIAL_HEADING && filter->options.dof==FUSION_DOF_9 && filter->mag_sample_fresh &&\n            sample->mag_norm>1e-8f) {',
         'initial magnetic heading'),
        ('    bool compensate = filter->motion_accel_ready &&',
         '    bool compensate = AUDIT_MOTION_COMPENSATION && filter->motion_accel_ready &&',
         'motion compensation decision'),
        ('(filter->noise.accel_variance[i]+deviation*deviation)/scale : filter->noise.accel_variance[i];',
         '(filter->noise.accel_variance[i]+(AUDIT_ACCEL_INFLATION ? deviation*deviation : 0))/scale : filter->noise.accel_variance[i];',
         'filtered acceleration inflation'),
        ('if (!FUSION_ESTIMATE_BIAS || !filter->noise.rest_detected) return;',
         'if (!FUSION_ESTIMATE_BIAS || !AUDIT_REST_BIAS || !filter->noise.rest_detected) return;',
         'direct rest bias'),
        ('    /* Account for tilt uncertainty in the heading measurement variance. */',
         '    if (AUDIT_HEADING_TILT_MARGIN) {\n    /* Account for tilt uncertainty in the heading measurement variance. */',
         'heading tilt margin open'),
        ('    r+=filter->options.eskf.heading_tilt_noise_scale*fmaxf(tilt_r,0);',
         '    r+=filter->options.eskf.heading_tilt_noise_scale*fmaxf(tilt_r,0);\n    }',
         'heading tilt margin close'),
        ('        skew_symmetric(filter->motion_accel.gravity[0],filter->motion_accel.gravity[1],filter->motion_accel.gravity[2],h);',
         '        if (AUDIT_MOTION_COVARIANCE_SYNC)\n            skew_symmetric(filter->motion_accel.gravity[0],filter->motion_accel.gravity[1],filter->motion_accel.gravity[2],h);',
         'motion covariance projection'),
        ('            for (int j=0; j<3; ++j) {\n                float p=0;\n                for (int k=0; k<3; ++k)',
         '            if (AUDIT_MOTION_COVARIANCE_SYNC) for (int j=0; j<3; ++j) {\n                float p=0;\n                for (int k=0; k<3; ++k)',
         'motion covariance synchronization'),
        ('    if (FUSION_ESTIMATE_BIAS) initialize_gyro_bias(filter,&sample);',
         '    if (FUSION_ESTIMATE_BIAS) {\n        if (AUDIT_STARTUP_BIAS) initialize_gyro_bias(filter,&sample);\n    }',
         'startup bias without entering bias-off branch'),
        ('    bool filter_gravity=filter->options.eskf.gravity_observation_tau>0;',
         '    bool filter_gravity=AUDIT_GRAVITY_LOWPASS && filter->options.eskf.gravity_observation_tau>0;',
         'gravity low-pass observation'),
        ('    correct_gravity(filter,gravity_observation);',
         '    if (AUDIT_GRAVITY_CORRECTION) correct_gravity(filter,gravity_observation);',
         'gravity correction'),
        ('    filter->Mag=correct_heading(filter,&sample);',
         '    filter->Mag=AUDIT_HEADING_CORRECTION ? correct_heading(filter,&sample) : false;',
         'heading correction'),
    ]
    for before, after, label in replacements:
        e = _replace(e, before, after, label)

    a = sources['adaptive_noise.c']
    replacements = [
        ('    if (!FUSION_LEARN_NOISE) return;',
         '    if (!FUSION_LEARN_NOISE || (sensor==0 && !AUDIT_GYRO_LEARNING) ||\n        (sensor==1 && !AUDIT_ACCEL_LEARNING) || (sensor==2 && !AUDIT_MAG_LEARNING)) return;',
         'independent sensor variance learning'),
        ('        noise_lowpass_update(&s->mag_shape_filter, shape, MAG_CURRENT_TAU, mag_dt, filtered);',
         '        if (AUDIT_MAG_SHAPE_LOWPASS)\n            noise_lowpass_update(&s->mag_shape_filter, shape, MAG_CURRENT_TAU, mag_dt, filtered);\n        else memcpy(filtered,shape,sizeof(filtered));',
         'magnetic shape low-pass'),
        ('                s->mag_ref_norm += kref*(s->mag_norm-s->mag_ref_norm);\n                s->mag_ref_dip += kref*(s->mag_dip-s->mag_ref_dip);',
         '                if (AUDIT_MAG_REFERENCE_TRACKING) {\n                    s->mag_ref_norm += kref*(s->mag_norm-s->mag_ref_norm);\n                    s->mag_ref_dip += kref*(s->mag_dip-s->mag_ref_dip);\n                }',
         'accepted magnetic reference tracking'),
        ('if (s->mag_disturbed && s->candidate_time >= s->params.mag_new_time) {',
         'if (AUDIT_MAG_REACQUISITION && s->mag_disturbed && s->candidate_time >= s->params.mag_new_time) {',
         'magnetic field reacquisition'),
        ('s->mag_weight = s->reject_time < s->params.mag_max_reject_time ? 0 : 1;',
         's->mag_weight = (!AUDIT_MAG_RECOVERY || s->reject_time < s->params.mag_max_reject_time) ? 0 : 1;',
         'long disturbed magnetic recovery'),
        ('    if (!s->mag_reference_valid || !gravity_valid || mag_n <= 1e-8f || s->mag_elapsed > MAG_MAX_AGE) s->mag_weight = 0;',
         '    if (!AUDIT_MAG_REJECTION) s->mag_weight = 1;\n    if (!s->mag_reference_valid || !gravity_valid || mag_n <= 1e-8f || s->mag_elapsed > MAG_MAX_AGE) s->mag_weight = 0;',
         'magnetic rejection bypass before final validity guards'),
        ('(FUSION_ADAPTIVE_NOISE ? deviation*deviation+movement : 0);',
         '((FUSION_ADAPTIVE_NOISE && AUDIT_ACCEL_INFLATION) ? deviation*deviation+movement : 0);',
         'raw acceleration residual and movement inflation'),
        ('(s->mag_variance[i]+s->params.mag_model_variance)/\n            (FUSION_ADAPTIVE_NOISE ? s->mag_weight : 1) : 0;',
         '(s->mag_variance[i]+(AUDIT_MAG_MODEL_VARIANCE ? s->params.mag_model_variance : 0))/\n            ((FUSION_ADAPTIVE_NOISE && AUDIT_MAG_WEIGHT_SCALING) ? s->mag_weight : 1) : 0;',
         'magnetic covariance weight and model variance'),
    ]
    for before, after, label in replacements:
        a = _replace(a, before, after, label)

    m = sources['motion_accel.c']
    replacements = [
        ('    } else {\n        float x[3], ap[9] = {0}, p[9] = {0};',
         '    } else if (AUDIT_MOTION_KF) {\n        float x[3], ap[9] = {0}, p[9] = {0};',
         'established auxiliary motion KF'),
        ('if (mn > 1e-6f && fabsf(ratio-1.0f) <= f->params.mag_tolerance) {',
         'if (AUDIT_MOTION_MAG_CORRECTION && mn > 1e-6f && fabsf(ratio-1.0f) <= f->params.mag_tolerance) {',
         'auxiliary magnetic inclination correction'),
        ('        correct(f, h, 1.0f+dot(predicted,predicted), GRAVITY_NORM_VARIANCE);',
         '        if (AUDIT_MOTION_NORM_CORRECTION)\n            correct(f, h, 1.0f+dot(predicted,predicted), GRAVITY_NORM_VARIANCE);',
         'auxiliary gravity norm pseudo-measurement'),
    ]
    for before, after, label in replacements:
        m = _replace(m, before, after, label)

    updated = {'filter.h': h, 'Eskf.c': e, 'adaptive_noise.c': a, 'motion_accel.c': m}
    for name, content in updated.items():
        paths[name].write_text(content)

