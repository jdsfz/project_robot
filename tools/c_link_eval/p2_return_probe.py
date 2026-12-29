"""Isolated Gazebo mission process. Inject faults only at C's A-link boundary."""
import json
import os
from pathlib import Path
import sys
import time

from p2_guard import isolated


def main():
    if not isolated(os.environ) or os.getenv('P2_GAZEBO') != '1':
        sys.exit('Require isolated P2 Gazebo')
    from robot_mission import mission_node
    directory = Path(sys.argv[1]).resolve()
    fault = directory.name
    if fault not in ('reject', 'missing', 'normal-1', 'normal-2') or (directory / 'mission.db').exists():
        sys.exit('Require a new run directory')

    class ProbeNode(mission_node.MissionNode):
        def _send_goal(self, request):
            if request.goal.endswith('/base'):
                if fault == 'reject':
                    self.log('warn', 'P2 injected rejection before sending base goal')
                    requests, events = self.link.goal_response(
                        request.goal, False, '', self.now(), time.monotonic_ns())
                    self._run(requests)
                    self._feed(events)
                    return
                if fault == 'missing':
                    tick = self.link.tick

                    def filtered(now, mono):
                        requests, events = tick(now, mono)
                        kept = []
                        for event in events:
                            row = json.loads(event)
                            if row['event'] == 'stopped' and row['goal'] == request.goal:
                                self.log('warn', 'P2 suppressed stop ' + event)
                            else:
                                kept.append(event)
                        return requests, kept

                    self.link.tick = filtered
            super()._send_goal(request)

    mission_node.MissionNode = ProbeNode
    mission_node.main(args=['--ros-args', '--params-file',
                            'src/robot_mission/config/mission.gazebo_demo.yaml',
                            '-p', 'env:=gazebo', '-p', 'p0_enabled:=true',
                            '-p', 'p0_haiku:=false', '-p', 'use_sim_time:=true',
                            '-p', 'd_tcp_enable:=false', '-p', f'db_path:={directory}/mission.db'])


if __name__ == '__main__':
    main()
