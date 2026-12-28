"""Regression tests for tools/identify_gas_spring.py geometry and OLS recovery."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
import identify_gas_spring as gas_id  # noqa: E402
import lqr_robot_dynamics as dynamics  # noqa: E402


class GasSpringIdentificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geom = gas_id.load_chassis_geometry(ROOT / 'config/chassis_params.yaml')
        cls.leg_samples = dynamics.read_leg_samples(ROOT / 'tools/data/leg_mass_properties0820.csv')
        cls.leg_mass_kg = dynamics.RobotParameters().leg_mass_each_kg

    def test_cad_reference_torque_matches_cpp(self):
        # Same Chassis3 CAD projection and motor angles as tests/chassis/coordinate_boundaries.cpp
        geom = dict(self.geom)
        geom['ad'] = 0.0892297657233
        geom['cd'] = 0.1118818879618
        poses = {
            'left': (0.5103501818441045, -0.7199505686785193, 1),
            'right': (2.6312424717456544, -2.421642084911274, -1),
        }
        for side, (q_b, q_d, branch) in poses.items():
            kin = gas_id.leg_kinematics_and_spring(side, q_b, q_d, 0.0, 0.0, geom)
            self.assertIsNotNone(kin)
            torque_db = -300.0 * kin['g_spring_db']
            torque_d, torque_b = torque_db[0], torque_db[1]
            self.assertLess(abs(torque_b + branch * 12.72), 1e-3)
            self.assertLess(abs(torque_d - branch * 12.72), 1e-3)

            # Check analytic dL_s/dq matches central finite difference of L_s.
            eps = 1e-6
            lp_d = gas_id.leg_kinematics_and_spring(side, q_b, q_d + eps, 0.0, 0.0, geom)['spring_length_m']
            lm_d = gas_id.leg_kinematics_and_spring(side, q_b, q_d - eps, 0.0, 0.0, geom)['spring_length_m']
            lp_b = gas_id.leg_kinematics_and_spring(side, q_b + eps, q_d, 0.0, 0.0, geom)['spring_length_m']
            lm_b = gas_id.leg_kinematics_and_spring(side, q_b - eps, q_d, 0.0, 0.0, geom)['spring_length_m']
            fd = np.array([(lp_d - lm_d) / (2.0 * eps), (lp_b - lm_b) / (2.0 * eps)])
            np.testing.assert_allclose(kin['g_spring_db'], fd, atol=1e-7, rtol=1e-7)

    def _synthesize_records(self, truth: dict, mode: str, noise_std_nm: float = 0.0):
        rng = np.random.default_rng(42)
        dt = 0.01
        t = np.arange(0.0, 16.0, dt)
        # Two-segment excitation: slow sweep (0.125 Hz) + faster sweep (0.7 Hz) to separate c from f_c.
        leg_l = np.where(
            t < 10.0,
            0.23 + 0.055 * np.sin(2.0 * math.pi * 0.125 * t),
            0.23 + 0.050 * np.sin(2.0 * math.pi * 0.70 * (t - 10.0)),
        )
        leg_l_dot = np.gradient(leg_l, dt)

        l_ref = {
            side: gas_id.spring_length_at_leg_pose(side, 0.22, self.geom)
            for side in ('left', 'right')
        }
        seeds = {'left': (0.0, 0.0), 'right': (0.0, 0.0)}
        records = []
        for idx, (ti, li, ldi) in enumerate(zip(t, leg_l, leg_l_dot)):
            q = [0.0] * 4
            dq = [0.0] * 4
            tau = [0.0] * 4
            pitch_deg, roll_deg = 2.5, -1.5
            for s_idx, side in enumerate(('left', 'right')):
                hw = gas_id.LEFT_HARDWARE if side == 'left' else gas_id.RIGHT_HARDWARE
                offset = self.geom[f'{side}_leg_angle_offset']
                raw_angle = offset if hw['leg_coordinate_sign'] < 0 else offset
                hx = float(li) * math.sin(raw_angle)
                hz = -float(li) * math.cos(raw_angle)
                sol = gas_id.inverse_kinematics(hx, hz, hw['branch'], self.geom, *seeds[side])
                if sol is None:
                    for sd in range(-3, 4):
                        for sb in range(-3, 4):
                            sol = gas_id.inverse_kinematics(hx, hz, hw['branch'], self.geom, float(sd), float(sb))
                            if sol is not None:
                                break
                        if sol is not None:
                            break
                self.assertIsNotNone(sol)
                seeds[side] = sol
                q_d, q_b = sol
                kin0 = gas_id.leg_kinematics_and_spring(side, q_b, q_d, 0.0, 0.0, self.geom)
                # Compute joint velocity consistent with pure radial extension rate ldi.
                v_end = np.array([ldi * math.sin(raw_angle), -ldi * math.cos(raw_angle)])
                dq_db = np.linalg.solve(kin0['jacobian'], v_end)
                kin = gas_id.leg_kinematics_and_spring(side, q_b, q_d, float(dq_db[1]), float(dq_db[0]), self.geom)
                p = truth[side]
                sign_v = gas_id.smooth_sign(kin['spring_velocity_m_s'], 0.002)
                f_spring = (p['F_ref_n']
                            + p['k_n_per_m'] * (l_ref[side] - kin['spring_length_m'])
                            - p['c_ns_per_m'] * kin['spring_velocity_m_s']
                            - p['f_c_n'] * sign_v)
                tau_grav = gas_id.gravity_torque_db(
                    kin, self.leg_samples, self.geom, self.leg_mass_kg, mode,
                    math.radians(pitch_deg), math.radians(roll_deg))
                tau_fb_db = tau_grav - kin['g_spring_db'] * f_spring + rng.normal(0.0, noise_std_nm, size=2)
                q[s_idx * 2], q[s_idx * 2 + 1] = q_b, q_d
                dq[s_idx * 2], dq[s_idx * 2 + 1] = float(dq_db[1]), float(dq_db[0])
                tau[s_idx * 2], tau[s_idx * 2 + 1] = float(tau_fb_db[1]), float(tau_fb_db[0])

            records.append({
                'monotonic_ns': int(round(ti * 1e9)),
                'left_leg_fresh': True,
                'right_leg_fresh': True,
                'motor_target_mode': [1, 1, 1, 1, 1, 1],
                'joint_position_feedback_rad': q,
                'joint_velocity_feedback_rad_s': dq,
                'joint_torque_feedback_nm': tau,
                'pitch_deg': pitch_deg,
                'roll_deg': roll_deg,
            })
        return records

    def test_suspended_recovery_with_noise(self):
        truth = {
            'left': {'F_ref_n': 325.0, 'k_n_per_m': 2400.0, 'c_ns_per_m': 35.0, 'f_c_n': 12.0},
            'right': {'F_ref_n': 312.0, 'k_n_per_m': 2650.0, 'c_ns_per_m': 28.0, 'f_c_n': 9.5},
        }
        records = self._synthesize_records(truth, mode='suspended', noise_std_nm=0.05)
        for side in ('left', 'right'):
            res = gas_id.identify_side(
                records, side, self.geom, self.leg_samples, self.leg_mass_kg,
                mode='suspended', ref_leg_length_m=0.22, vel_deadband_m_s=0.002,
                min_lever_arm_m_per_rad=1e-3, max_joint_speed_rad_s=6.0,
                require_torque_mode=True, ignore_imu=False)
            self.assertTrue(res['valid'])
            est = res['fits']['full']['parameters']
            self.assertAlmostEqual(est['F_ref_n'], truth[side]['F_ref_n'], delta=0.5)
            self.assertAlmostEqual(est['k_n_per_m'], truth[side]['k_n_per_m'], delta=25.0)
            self.assertAlmostEqual(est['c_ns_per_m'], truth[side]['c_ns_per_m'], delta=5.0)
            self.assertAlmostEqual(est['f_c_n'], truth[side]['f_c_n'], delta=0.8)
            self.assertGreater(res['observed_stiffness_ratio_K'], 1.1)

    def test_standing_mode_and_cli_jsonl_and_csv(self):
        truth = {
            'left': {'F_ref_n': 340.0, 'k_n_per_m': 2000.0, 'c_ns_per_m': 15.0, 'f_c_n': 8.0},
            'right': {'F_ref_n': 335.0, 'k_n_per_m': 2100.0, 'c_ns_per_m': 18.0, 'f_c_n': 7.0},
        }
        records = self._synthesize_records(truth, mode='standing', noise_std_nm=0.0)
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            jsonl_path = tmp / 'standing.jsonl'
            out_json = tmp / 'report.json'
            jsonl_path.write_text('\n'.join(json.dumps(r) for r in records) + '\n')
            proc = subprocess.run(
                [sys.executable, str(ROOT / 'tools/identify_gas_spring.py'),
                 str(jsonl_path), '--mode', 'standing', '--output-json', str(out_json)],
                check=True, capture_output=True, text=True)
            self.assertIn('left_spring_stiffness_n_per_m:', proc.stdout)
            report = json.loads(out_json.read_text())
            for side in ('left', 'right'):
                est = report[side]['fits']['full']['parameters']
                self.assertAlmostEqual(est['F_ref_n'], truth[side]['F_ref_n'], places=3)
                self.assertAlmostEqual(est['k_n_per_m'], truth[side]['k_n_per_m'], places=1)
                self.assertAlmostEqual(est['c_ns_per_m'], truth[side]['c_ns_per_m'], places=2)
                self.assertAlmostEqual(est['f_c_n'], truth[side]['f_c_n'], places=3)

            # Also verify CSV loader path.
            csv_path = tmp / 'standing.csv'
            with csv_path.open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow([
                    'monotonic_ns', 'pitch_deg', 'roll_deg',
                    'left_q_b', 'left_q_d', 'left_dq_b', 'left_dq_d', 'left_tau_b', 'left_tau_d',
                    'right_q_b', 'right_q_d', 'right_dq_b', 'right_dq_d', 'right_tau_b', 'right_tau_d',
                ])
                for r in records[:200]:
                    q = r['joint_position_feedback_rad']
                    dq = r['joint_velocity_feedback_rad_s']
                    tau = r['joint_torque_feedback_nm']
                    writer.writerow([
                        r['monotonic_ns'], r['pitch_deg'], r['roll_deg'],
                        q[0], q[1], dq[0], dq[1], tau[0], tau[1],
                        q[2], q[3], dq[2], dq[3], tau[2], tau[3],
                    ])
            csv_records = gas_id.load_records(csv_path)
            self.assertEqual(len(csv_records), 200)
            res = gas_id.identify_side(
                csv_records, 'left', self.geom, self.leg_samples, self.leg_mass_kg,
                mode='standing', ref_leg_length_m=0.22, vel_deadband_m_s=0.002,
                min_lever_arm_m_per_rad=1e-3, max_joint_speed_rad_s=6.0,
                require_torque_mode=True, ignore_imu=False)
            self.assertTrue(res['valid'])
            self.assertAlmostEqual(res['fits']['full']['parameters']['F_ref_n'], 340.0, places=2)


if __name__ == '__main__':
    unittest.main()
