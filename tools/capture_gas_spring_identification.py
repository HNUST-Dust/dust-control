#!/usr/bin/env python3
"""Read-only ROS 2 telemetry capture for gas spring system identification.

Subscribes to the full-rate 1 kHz ChassisTelemetry sample stream and records
JSONL records suitable for offline fitting with tools/identify_gas_spring.py.
"""
import argparse
import json
from pathlib import Path
import time

from capture_motion_diagnostics import (
    JsonlWriter,
    MINIMUM_VERSION,
    configuration_metadata,
    sample_record,
)


def is_joint_torque_active(msg):
    """Return True when at least one leg is fresh and driven in torque mode."""
    modes = list(msg.motor_target_mode)
    if len(modes) < 6:
        return False
    left_active = bool(msg.left_leg_fresh) and modes[2] == 1 and modes[3] == 1
    right_active = bool(msg.right_leg_fresh) and modes[4] == 1 and modes[5] == 1
    return left_active or right_active


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from dust_control.msg import ChassisTelemetry

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True,
                        help='Output JSONL path (must not already exist)')
    parser.add_argument('--duration', type=float, default=30.0,
                        help='Capture duration in seconds after arming trigger')
    parser.add_argument('--wait', type=float, default=120.0,
                        help='Maximum wait time in seconds before trigger')
    parser.add_argument('--topic', default='/dust_control/chassis/telemetry_samples',
                        help='ChassisTelemetry topic (default: full-rate samples)')
    parser.add_argument('--config-dir', type=Path,
                        default=Path(__file__).resolve().parents[1] / 'config',
                        help='Config directory recorded for provenance metadata')
    parser.add_argument('--mode', choices=('suspended', 'standing'), default='suspended',
                        help='Experimental setup tag written into each sample')
    parser.add_argument('--record-immediately', action='store_true',
                        help='Start recording on the first valid leg sample without waiting for torque mode')
    parser.add_argument('--min-version', type=int, default=MINIMUM_VERSION)
    args = parser.parse_args()
    if args.duration <= 0 or args.wait <= 0:
        parser.error('durations must be positive')

    args.output.parent.mkdir(parents=True, exist_ok=True)
    writer = JsonlWriter(args.output)
    rclpy.init()
    node = rclpy.create_node('gas_spring_id_recorder')

    start = None
    armed_time = time.monotonic()
    samples = 0
    active_samples = 0
    schema_validated = False
    failure = None
    length_bounds = {
        'left': [float('inf'), float('-inf')],
        'right': [float('inf'), float('-inf')],
    }

    def update_bounds(side, value, fresh):
        if fresh and value == value:
            lo, hi = length_bounds[side]
            length_bounds[side] = [min(lo, float(value)), max(hi, float(value))]

    def receive(msg):
        nonlocal start, samples, active_samples, schema_validated
        received_ns = time.monotonic_ns()
        if msg.version < args.min_version:
            return
        active = is_joint_torque_active(msg)
        leg_ready = bool(msg.left_leg_fresh) or bool(msg.right_leg_fresh)
        record = sample_record(msg, 'gas_spring_id', args.mode, received_ns, writer.drops)
        if not schema_validated:
            json.dumps(record, allow_nan=False)
            schema_validated = True
            print(f'SCHEMA_OK: telemetry version {msg.version} on {args.topic}', flush=True)
        if start is None:
            trigger = leg_ready if args.record_immediately else active
            if not trigger:
                return
            start = time.monotonic()
            print(f'CAPTURING: {args.duration:g}s window started ({args.mode}); '
                  'slowly sweep leg length across target range.', flush=True)
        writer.submit(record)
        samples += 1
        active_samples += int(active)
        update_bounds('left', msg.left_length_m, msg.left_leg_fresh)
        update_bounds('right', msg.right_length_m, msg.right_leg_fresh)

    node.create_subscription(ChassisTelemetry, args.topic, receive, qos_profile_sensor_data)
    trigger_desc = 'first fresh leg sample' if args.record_immediately else 'active joint torque mode'
    print(f'ARMED: waiting on {args.topic} for {trigger_desc}.', flush=True)

    try:
        while rclpy.ok():
            if writer.error:
                failure = writer.error
                break
            now = time.monotonic()
            if start is not None and now - start >= args.duration:
                break
            if start is None and now - armed_time >= args.wait:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        print('INTERRUPTED: finishing capture cleanly.', flush=True)
    except Exception as error:
        failure = f'{type(error).__name__}: {error}'
    finally:
        writer.close()
        if writer.error and not failure:
            failure = writer.error
        node.destroy_node()
        rclpy.shutdown()

    def clean_bounds(pair):
        return None if pair[0] > pair[1] else [round(pair[0], 5), round(pair[1], 5)]

    summary = {
        'scenario': 'gas_spring_id',
        'mode': args.mode,
        'topic': args.topic,
        'samples_received': samples,
        'samples_written': writer.written,
        'active_torque_samples': active_samples,
        'recorder_queue_drops': writer.drops,
        'duration_s': None if start is None else round(time.monotonic() - start, 3),
        'leg_length_range_m': {
            'left': clean_bounds(length_bounds['left']),
            'right': clean_bounds(length_bounds['right']),
        },
        'output': str(args.output),
        'required_telemetry_version': args.min_version,
        'schema_validated': schema_validated,
        'error': failure,
        'configuration': configuration_metadata(args.config_dir)
            if args.config_dir.is_dir() else None,
    }
    args.output.with_suffix('.summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if k != 'configuration'}, indent=2), flush=True)
    if failure:
        raise SystemExit(f'Capture failed: {failure}')
    if not writer.written:
        raise SystemExit('No samples written: check robot state and topic.')


if __name__ == '__main__':
    main()
