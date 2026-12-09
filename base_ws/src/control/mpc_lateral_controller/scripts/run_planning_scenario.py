#!/usr/bin/python3
"""Run the stock planning scenario lifecycle with its lateral controller replaced."""

import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import sys


STOCK_LAUNCH = ('trajectory_follower', 'pp_pi_autoware.launch')
STATE_ARGUMENT = 'kinematic_state_topic'


def file_identity(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return {'path': str(path), 'sha256': digest.hexdigest()}


def verify_runner_seam(path):
    tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    matches = [call for call in ast.walk(tree) if isinstance(call, ast.Call)
               and isinstance(call.func, ast.Name) and call.func.id == '_launch'
               and len(call.args) == 2 and all(isinstance(arg, ast.Constant) for arg in call.args)
               and tuple(arg.value for arg in call.args) == STOCK_LAUNCH]
    if len(matches) != 1 or [arg.arg for arg in matches[0].keywords] != [STATE_ARGUMENT]:
        raise ValueError(f'Unsupported scenario validator controller launch in {path}')


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mpc-config', required=True, type=lambda value: Path(value).resolve(strict=True))
    parser.add_argument('--model', choices=('kinematic', 'dynamic', 'dynamic_lut', 'dynamic_pacejka'),
                        default='kinematic')
    parser.add_argument('--horizon-steps', type=int, default=30)
    parser.add_argument('--prediction-dt-s', type=float, default=0.05)
    parser.add_argument('--fine-steering-steps', type=int, default=0)
    parser.add_argument('--tail-block-steps', type=int, default=1)
    parser.epilog = 'Pass the stock validator YAML or --execution, plus any --check, --dry-run or resume options.'
    return parser.parse_known_args()


def main():
    args, validator_args = parse_args()
    try:
        from rospkg import RosPack
        from roslib.packages import find_node

        root = Path(os.environ['AJOUNICE_ROOT']).resolve(strict=True)
        install = root / 'base_ws/install_aw149'
        validator_src = root / 'base_ws/src/planning_addons/planning_scenario_validator/src'
        verify_runner_seam(validator_src / 'planning_scenario_validator/runner.py')
        sys.path.insert(0, str(validator_src))
        from planning_scenario_validator import executions, runner

        packages = RosPack()
        installed_follower = install / 'share/trajectory_follower'
        installed_pi = install / 'lib/trajectory_follower/longi_pi_autoware'
        if (Path(packages.get_path('trajectory_follower')).resolve() != installed_follower.resolve()
                or [Path(path).resolve() for path in find_node('trajectory_follower', 'longi_pi_autoware') or []]
                != [installed_pi.resolve(strict=True)]):
            raise ValueError('Load the planning AW149 overlay and expose only the MPC controller package')
        mpc_binary = find_node('mpc_lateral_controller', 'mpc_lateral_node') or []
        if len(mpc_binary) != 1:
            raise ValueError(f'Expected one MPC controller executable, found {mpc_binary}')
        mpc_launch = Path(packages.get_path('mpc_lateral_controller')) / 'launch/mpc_pi.launch'
        follower_cfg = root / 'base_ws/src/control/trajectory_follower/config'
        files = {
            'adapter': Path(__file__).resolve(), 'launch': mpc_launch.resolve(),
            'mpc_binary': Path(mpc_binary[0]).resolve(), 'pi_binary': installed_pi.resolve(),
            'mpc_config': args.mpc_config, 'vehicle_config': root / 'configs/vehicle/ioniq5.yaml',
            'common_config': follower_cfg / 'trajectory_follower_autoware.yaml',
            'pi_config': follower_cfg / 'longi_pi_autoware.yaml',
        }
        launch_arguments = {key: str(files[key]) for key in ('mpc_config', 'vehicle_config', 'common_config', 'pi_config')}
        launch_arguments.update(shadow=False, model=args.model, horizon_steps=args.horizon_steps,
                                prediction_dt_s=args.prediction_dt_s, fine_steering_steps=args.fine_steering_steps,
                                tail_block_steps=args.tail_block_steps)
        evidence = {'launch_arguments': launch_arguments, 'files': {key: file_identity(path) for key, path in files.items()}}

        stock_launch = runner._launch
        stock_contract = runner.resolve_localization_contract

        def launch(package, filename, **arguments):
            if (package, filename) != STOCK_LAUNCH:
                return stock_launch(package, filename, **arguments)
            if set(arguments) != {STATE_ARGUMENT}:
                raise ValueError('Unsupported stock controller arguments: ' + ', '.join(arguments))
            for name, path in files.items():
                if file_identity(path) != evidence['files'][name]:
                    raise ValueError(f'MPC launch artifact changed during the campaign: {path}')
            command = stock_launch('mpc_lateral_controller', 'mpc_pi.launch', **arguments, **launch_arguments)
            return ['roslaunch', str(files['launch']), *command[3:]]

        def localization_contract(*positional, **keyword):
            contract = stock_contract(*positional, **keyword)
            identity = {'planning_fingerprint': contract['fingerprint'], 'lateral_controller': evidence}
            digest = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
            return {**contract, **identity, 'fingerprint': digest}

        runner._launch = launch
        runner.resolve_localization_contract = localization_contract
        executions.resolve_localization_contract = localization_contract
        print(f'Scenario lateral controller: {mpc_binary[0]} ({args.model})', flush=True)
        print(f'Scenario longitudinal controller: {installed_pi}', flush=True)
        return runner.main(validator_args)
    except (ImportError, KeyError, OSError, ValueError) as error:
        print(f'MPC scenario validator: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
