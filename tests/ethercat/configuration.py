"""Application schema 4 and PDO configuration fail before any bus access."""
import copy
import pathlib
import shutil
import subprocess
import sys
import tempfile
import yaml

exe, source = sys.argv[1:]
with tempfile.TemporaryDirectory() as temporary:
    directory = pathlib.Path(temporary)
    for path in pathlib.Path(source).glob('*.yaml'):
        shutil.copy(path, directory / path.name)
    baseline = {path.name: yaml.safe_load(path.read_text()) for path in directory.glob('*.yaml')}

    def run(changes=None, valid=False):
        docs = copy.deepcopy(baseline)
        if changes:
            changes(docs)
        for name, content in docs.items():
            (directory / name).write_text(yaml.safe_dump(content, sort_keys=False))
        result = subprocess.run([exe, str(directory)], text=True, capture_output=True)
        assert result.returncode == (0 if valid else 1), (result.stdout, result.stderr)

    run(valid=True)

    # Legacy single-adapter DTG1 configuration remains supported.
    def legacy_dtg1(d):
        d['dust_control.yaml']['adapters'] = {
            'base': {
                'protocol': 'dtg1',
                'alias': 0,
                'position': 0,
                'vendor_id': 3415,
                'product_code': 1146372913,
            }
        }
        d['dust_control.yaml']['modules']['chassis'] = {
            'enabled': True,
            'sensor_adapter': 'base',
            'thread': {'cpu': 2, 'priority': 70},
        }
        d['dust_control.yaml']['modules']['gimbal']['adapter'] = None
        d['dust_control.yaml']['modules']['ui']['adapter'] = 'base'
        for m in d['motors_params.yaml']['motors']:
            m['adapter'] = 'base'
            m['bus'] = 3 if m['name'].startswith('left_') else 2
    run(legacy_dtg1, valid=True)

    run(lambda d: d['dust_control.yaml'].__setitem__('schema_version', 2))
    run(lambda d: d['dust_control.yaml']['adapters']['adapter1'].__setitem__('serial', 'old-usb'))
    run(lambda d: d['dust_control.yaml']['ethercat'].__setitem__('master_index', 256))
    run(lambda d: d['dust_control.yaml']['ethercat']['thread'].__setitem__('priority', 100))
    run(lambda d: d['dust_control.yaml']['modules']['chassis'].__setitem__('remote_adapter', 'absent'))
    run(lambda d: d['dust_control.yaml']['modules']['chassis'].__setitem__('imu_adapter', 'absent'))
    run(lambda d: d['dust_control.yaml']['modules']['chassis'].__setitem__('sensor_adapter', 'adapter2'))
    run(lambda d: d['dust_control.yaml']['adapters']['adapter1'].__setitem__('protocol', 'generic'))
    run(lambda d: d['dust_control.yaml']['adapters']['adapter1'].__setitem__('strict_hi91_crc', True))
    run(lambda d: d['dust_control.yaml']['ethercat'].__setitem__('cycle_time_us', 1000))
    run(lambda d: d['dust_control.yaml'].__setitem__('schema_version', 3))
    run(lambda d: d['dust_control.yaml']['adapters']['adapter1'].pop('vendor_id'))
    run(lambda d: d['motors_params.yaml']['motors'][0].__setitem__('adapter', 'absent'))
    run(lambda d: d['motors_params.yaml']['motors'][0].__setitem__('freshness_deadline_us', 0))
    run(lambda d: d['sensors_params.yaml']['hi91'].__setitem__('freshness_deadline_us', 0))
    run(lambda d: d['chassis_params.yaml'].__setitem__('unknown', 1))
    # 老 schema 2 配置可以没有可选 LQR 块；显式接入必须校验模型范围。
    run(lambda d: d['chassis_params.yaml']['balance'].pop('lqr'), valid=True)
    run(lambda d: d['chassis_params.yaml']['balance']['lqr'].__setitem__('enabled', True))
    def lqr(d):
        p = d['chassis_params.yaml']
        p['balance']['lqr']['roll_sign'] = 1.0
        p['balance']['min_leg_length_m'] = .16
        p['balance']['max_leg_length_m'] = .30
        p['stool']['target_leg_length_m'] = .20
    run(lqr, valid=True)
    def wrong_mass(d):
        lqr(d)
        d['chassis_params.yaml']['mechanics']['robot_mass_kg'] = 13
    run(wrong_mass)
    run(lambda d: d['chassis_params.yaml']['balance']['lqr'].__setitem__('roll_sign', 0))
    run(lambda d: d['chassis_params.yaml']['balance']['lqr'].__setitem__('extra', 1))
    run(lambda d: d['chassis_params.yaml']['balance']['gimbal_follow'].__setitem__('yaw_sign', 0.0))
    run(lambda d: d['chassis_params.yaml']['balance']['gimbal_follow'].__setitem__('kp', -1.0))
    run(lambda d: d['chassis_params.yaml']['balance']['gimbal_follow'].__setitem__('extra', 1))
    run(lambda d: d['chassis_params.yaml']['gas_spring'].__setitem__('left_spring_stiffness_n_per_m', -1.0))
    run(lambda d: d['chassis_params.yaml']['gas_spring'].update(left_spring_stiffness_n_per_m=1000.0, left_spring_reference_length_m=0.0))
    def valid_linear_spring(d):
        gs = d['chassis_params.yaml']['gas_spring']
        gs['left_spring_stiffness_n_per_m'] = 2400.0
        gs['left_spring_reference_length_m'] = 0.165
        gs['right_spring_stiffness_n_per_m'] = 2500.0
        gs['right_spring_reference_length_m'] = 0.165
    run(valid_linear_spring, valid=True)
    run(lambda d: d['dust_control.yaml']['execution'].update(simulate=True, enable_output=True))
    run(lambda d: d['dust_control.yaml']['execution'].update(simulate=True, realtime=False), valid=True)
    run(lambda d: d['dust_control.yaml']['modules']['gimbal'].__setitem__('vision_shm_name', 'missing_slash'))
    run(lambda d: d['dust_control.yaml']['modules']['gimbal'].__setitem__('vision_shm_name', '/nested/slash'))
    run(lambda d: d['dust_control.yaml']['modules']['gimbal'].__setitem__('vision_shm_name', None), valid=True)

    # Motion estimation is optional for existing deployments; new values fail
    # validation before bus access, including calibration and unknown keys.
    run(lambda d: d['chassis_params.yaml'].pop('motion_estimation'), valid=True)
    run(lambda d: d['chassis_params.yaml'].__setitem__('motion_estimation', {}), valid=True)
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('wheel_speed_variance', -1))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('acceleration_variance', float('nan')))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('forward_acceleration_axis', 3))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('forward_acceleration_sign', 0))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('acceleration_max_yaw_rate_rad_s', 0))
    run(lambda d: d['chassis_params.yaml']['motion_estimation']['contact'].__setitem__('contact_loss_delay_s', 0))
    run(lambda d: d['chassis_params.yaml']['motion_estimation']['contact'].__setitem__('contact_off_fraction', .3))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('unknown', 1))
    run(lambda d: d['chassis_params.yaml']['motion_estimation'].__setitem__('reliability', {}))
    run(lambda d: d['chassis_params.yaml']['motion_estimation']['contact'].__setitem__('recovery_time_s', .1))

print('Application/PDO schema, bindings, missing files and retired configuration rejection passed')
