"""Frozen control/model identities shared by acquisition and offline metadata checks."""
import hashlib
import json
import re
from pathlib import Path
FIRMWARE_ID = 'AK80_Leptrino_RFOB_control_v2'
CONTROL_IMPLEMENTATION_ID = 'trans_controller_manual_v2'
LUGRE_IMPLEMENTATION_ID = 'sha256:d82b116964142ace660d22d05e58966a4c393649ba616d444d7fd2cdba005e49'
LEGACY_IMPLEMENTATION_ID = 'sha256:871356f87b967d51285dae2c3fc8a74257f83a54cda4418d3d188bd7086b8679'
PARAMETER_SHA256 = '9700a1e46f4f42197f04cf513ebe4f2690320ae7a785220573ebbc4039458323'
LEGACY_PARAMETERS = json.loads((Path(__file__).parent/'firmware/AK80_Leptrino_RFOB_control_v2/stribeck_parameters.json').read_bytes())
MODEL_IDENTITIES = {
    'LUGRE': ('v2_Q2', PARAMETER_SHA256),
    'LEGACY': ('legacy_Stribeck_Q1', hashlib.sha256(json.dumps(LEGACY_PARAMETERS, sort_keys=True, separators=(',', ':')).encode('utf-8')).hexdigest()),
}
ESTIMATOR_IDENTITIES = {'v2_Q2': LUGRE_IMPLEMENTATION_ID, 'legacy_Stribeck_Q1': LEGACY_IMPLEMENTATION_ID}

def lugre_details():
    header = (Path(__file__).parent/'firmware/AK80_Leptrino_RFOB_control_v2/rfob_parameters.h').read_text()
    coefficients = dict(re.findall(r'static constexpr T (\w+)=T\(([^)]+)\);', header))
    return {'dt_s': coefficients['dt'], 'inertia_kg_m2': coefficients['J'],
            'q_cutoff_hz': coefficients['f_q'], 'q_cutoff_unit': 'Hz', 'q_angular_cutoff': coefficients['g'],
            'initialization': 'reference_Q2_first_output_from_initialized_old_states',
            'discretization': 'frozen_exact_ZOH_Q2_output_before_state_update',
            'velocity_filter': 'learned_position_CAN_velocity_fusion',
            'torque_sign': 'reference_external_positive_feedback',
            **{'coefficient_'+k: v for k,v in coefficients.items()}}

def model_metadata(model_id):
    common = {'control_firmware_id': FIRMWARE_ID, 'control_implementation_id': CONTROL_IMPLEMENTATION_ID,
              'implementation_id': ESTIMATOR_IDENTITIES[model_id], 'estimator_implementation_id': ESTIMATOR_IDENTITIES[model_id],
              'schema': 'RFOB002', 'control_period_us': '500'}
    if model_id == 'v2_Q2':
        return {**common, **lugre_details(), 'firmware_variant': 'AK80_Leptrino_RFOB_test_v2', 'estimator': 'lugre-rfob-reference-zoh-v1',
                'model_id': model_id, 'q_order': '2', 'parameter_dataset': 'train_v2', 'n_trials': '10000',
                'best_trial': '8356', 'parameter_sha256': PARAMETER_SHA256, 'numeric_precision': 'mixed_float32_float64'}
    return {**common, 'firmware_variant': FIRMWARE_ID, **{k: str(v) for k,v in LEGACY_PARAMETERS.items()},
            'parameter_sha256': MODEL_IDENTITIES['LEGACY'][1], 'q_cutoff_unit': 'Hz',
            'q_angular_cutoff': '2*pi*q_cutoff_hz rad/s', 'numeric_precision': 'float32'}
