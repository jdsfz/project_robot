"""
P3-1: what a real (env=real) run must refuse because it only belongs to a simulation.

One rule set for the three places that decide whether a real run may start:
mission_node (start refusal), launch/mission.launch.py (plan) and
tools/c_link_eval/real_preflight.py (offline check). Pure Python: no ROS, no YAML, no file
or network access; the process environment is read only where a caller asks for it.

    problems(env, params, environ=None) -> [(key, reason), ...]   # [] unless env == 'real'
    file_env_problem(env, file_params)  -> (key, reason) or None
    process_environment()               -> os.environ, read only
    unseen(found, already)              -> [reason, ...] not yet named in already

params holds only values that were given on purpose (params file, launch argument,
--ros-args override), never a declared default: a default is not an input.

Refused for env=real (any other env returns nothing, so mock and Gazebo are unchanged):
- simulation switches unless exactly false: use_sim_time, use_fake_b, demo_clock,
  p0_enabled, p0_haiku, p0_locker, sim_locker_enabled;
- automatic approval unless exactly false: demo_approve_once;
- simulated inputs whenever given, whatever the value: sim_battery, sim_sensors_ok (the
  robot reads both from RobotStatus) and point_locker (a Gazebo position);
- simulation tuning unless off: sim_frame_receipt_timeout_ns (off: unset),
  sim_receipt_stale_grace_ns (off: 0);
- simulation switches of the process environment unless unset, empty or 0:
  P2_GAZEBO, P1_BATTERY, P0_LOCAL_LLM, P0_RESILIENCE;
- a params file that names another env than real in its own env key.

Not decided here, on purpose: the values a real run must have (points, sim_map_version,
... stay with a_link.startup_problems, so an unfilled real file is still refused), value
ranges other than the battery threshold, coordinates equal to the Gazebo files (real_preflight) and auto mode, which is
off at every start and only an operator at the robot switches on.

C 임의, 다른 파트 미합의: which names count as simulation only and the reason texts are C's
own choice for its own start checks. Passing this guard is not a permission to drive.
"""

import os
import re

REAL = 'real'
# Launch arguments and node parameters that switch a simulation on.
SIM_SWITCHES = ('use_sim_time', 'use_fake_b', 'demo_clock', 'p0_enabled', 'p0_haiku',
                'p0_locker', 'sim_locker_enabled', 'gazebo_pi')
# Approval without an operator.
AUTO_APPROVAL = ('demo_approve_once',)
# Values that stand in for something the real robot or A reports itself.
SIM_INPUTS = ('sim_battery', 'sim_sensors_ok', 'point_locker')
# Simulation tuning and the value that means off.
SIM_TUNING = {'sim_frame_receipt_timeout_ns': None, 'sim_receipt_stale_grace_ns': 0}
# Environment variables the Gazebo tools set to switch simulation behaviour on.
SIM_ENVIRON = ('P2_GAZEBO', 'P1_BATTERY', 'P0_LOCAL_LLM', 'P0_RESILIENCE')
ENV_OFF = ('', '0')
# Reasons kept word for word from the checks that existed before this module.
KEPT = {'use_sim_time': 'use_sim_time must be false for env=real',
        'demo_approve_once': 'demo_approve_once is mock only, refused for env=real'}


def persistent_path(value):
    return isinstance(value, str) and os.path.isabs(value) and bool(os.path.basename(value))


def problems(env, params, environ=None):
    """
    Return [(key, reason)] for everything simulation-only in a real run, else [].

    params: {name: value} of the values given on purpose. environ: the process
    environment (os.environ) or None to leave it unchecked.
    """
    if env != REAL:
        return []
    out = []
    for key in SIM_SWITCHES + AUTO_APPROVAL:
        if key in params and params[key] is not False:
            what = 'automatic approval' if key in AUTO_APPROVAL else 'a simulation switch'
            out.append((key, KEPT.get(key) or (
                f'{key} is {what}, refused for env=real (got {params[key]!r})')))
    for key in SIM_INPUTS:
        if key in params:
            out.append((key, f'{key} is a simulated input, refused for env=real: '
                             'remove the key (the robot reports the real value)'))
    for key, off in SIM_TUNING.items():
        if key in params and not _is(params[key], off):
            out.append((key, f'{key} is simulation tuning, refused for env=real '
                             f'(got {params[key]!r})'))
    if 'db_path' in params and not persistent_path(params['db_path']):
        out.append(('db_path', 'db_path must be an absolute SQLite file path for env=real'))
    # A direct ros2 run can override env after loading a shipped Gazebo file.
    version = params.get('sim_config_version')
    if isinstance(version, str) and version.strip().lower().startswith('mission.gazebo'):
        out.append(('sim_config_version', 'sim_config_version identifies Gazebo, refused for env=real'))
    handover = params.get('sim_handover_point')
    if isinstance(handover, str) and handover.strip().lower().startswith('gz_classroom_'):
        out.append(('sim_handover_point', 'sim_handover_point identifies Gazebo, refused for env=real'))
    if params.get('heartbeat_enable', True) is not True:
        out.append(('heartbeat_enable', 'heartbeat_enable must be true for env=real'))
    if 'sim_min_battery' in params:
        minimum = params['sim_min_battery']
        if type(minimum) not in (float, int) or not 0 < minimum <= 1:
            out.append(('sim_min_battery', 'sim_min_battery must be in (0, 1] for env=real'))
    for key in SIM_ENVIRON:
        value = (environ or {}).get(key)
        if value is not None and str(value).strip() not in ENV_OFF:
            out.append((key, f'environment {key}={value} is a simulation switch, '
                             'refused for env=real: start from a shell without it'))
    return out


def process_environment():
    """Return the environment of this process, for callers that must not name it."""
    return os.environ


def file_env_problem(env, file_params):
    """Return (key, reason) when a real run is given the params file of another env."""
    named = (file_params or {}).get('env')
    if env != REAL or named is None or named == REAL:
        return None
    return ('env', f'params file is written for env={named!r}, refused for env=real: '
                   'its values are not real ones')


def unseen(found, already):
    """Return the reasons of found whose key no reason in already names yet."""
    known = ' '.join(already)
    return [reason for key, reason in found
            if not re.search(rf'(?<![A-Za-z0-9_]){re.escape(key)}(?![A-Za-z0-9_])', known)]


def _is(value, off):
    """Whether value is exactly the off value (False is not 0, 0.0 is not None)."""
    if off is None:
        return value is None
    return type(value) is type(off) and value == off
