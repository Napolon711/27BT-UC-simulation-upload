"""Pin executable and interface sources alongside every acceptance capture."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys


def manifest():
    module_root = Path(__file__).resolve().parents[1]
    bundle_root = Path(__file__).resolve().parents[2]
    sys_path_root = str(bundle_root)
    if sys_path_root not in sys.path:
        sys.path.insert(0, sys_path_root)
    from simulation_paths import ARENA_ROOT
    arena = ARENA_ROOT
    decision = Path(os.environ.get('DECISION_ROOT', bundle_root/'external-decision')).resolve()
    files = list((module_root/'tools').glob('*.py'))
    files += list((decision/'src/sentry_decide/include/sentry_decide').glob('*.hpp'))
    files += [arena/p for p in ('config/rules.json', 'simulation/target/release/rmuc-sim',
                               'simulation/src/physics.rs', 'rmuc_arena/engine.py', 'rmuc_arena/sdk.py')]
    files += [decision/p for p in ('src/sentry_decide/config/decision.yaml',
                                  'src/sentry_decide/config/observation_schema.json',
                                  'src/sentry_decide/tools/policy_contract.py',
                                  'src/sentry_decide/src/main.cpp',
                                  'src/sentry_decide/src/core.cpp',
                                  'src/sentry_decide/src/observation_wire.cpp',
                                  'src/sentry_decide/src/config_loader.cpp',
                                  'src/sentry_decide/src/ports_adapter.cpp',
                                  'src/sentry_decide/src/bt_nodes.cpp',
                                  'src/sentry_decide/trees/main.xml',
                                  'install/sentry_decide/lib/sentry_decide/sentry_decide_node',
                                  'install/ros2_libxr/lib/ros2_libxr/ros2_libxr_node')]
    return dict(arena_root=str(arena),
                upstream_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=arena, text=True).strip(),
                files={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)})
