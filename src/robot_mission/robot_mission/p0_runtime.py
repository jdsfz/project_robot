"""Gazebo single-AMR inputs. The default has no network workers or credentials."""
import json
import os
import time

from robot_mission import onboard_inference as inference

NS = 1_000_000_000


rule = inference.expected_choice


def p2_return_timeout_ns(environ):
    """Only called in the validated P0 Gazebo path. Provisional ROS-clock deadline."""
    from robot_mission.onboard_control import ros_local_only

    domain = environ.get('ROS_DOMAIN_ID', '')
    if (environ.get('P2_GAZEBO') == '1' and ros_local_only(environ)
            and environ.get('GZ_IP') == '127.0.0.1' and environ.get('GZ_PARTITION')
            and domain.isascii() and domain.isdecimal() and 1 <= len(domain) <= 3
            and 1 <= int(domain) <= 232):
        return 45 * NS
    return None


class Simulation:
    """Injectable faults available on an isolated Gazebo graph."""

    def __init__(self, haiku=False, local_llm=False):
        self.internet = self.api_up = self.local_up = self.camera_up = True
        self.heartbeat_up = self.nav_ready = True
        self.link_seen = None
        self.armed = self.cancel_pending = False
        self.remote = None
        self.haiku, self.local_llm = haiku, local_llm
        self.last_local = None
        if haiku or local_llm:
            port = os.environ.get('ONBOARD_LOCAL_PORT', '') or str(inference.LOCAL_PORT)
            self.port = port
            self.remote = inference.OnboardInference(
                environ={k: os.getenv(k, '') for k in ('ONBOARD_LOCAL_PORT', 'LLAMA_SERVER',
                                                        'ONBOARD_MODEL_FILE', 'ONBOARD_THREADS')},
                probe=lambda: self.internet,
                api=inference.ask_haiku_cli if haiku else None,
                local=self._local if local_llm else None, benchmark=local_llm)

    def _local(self, facts, call):
        if not self.local_up:
            raise OSError('simulated unavailable')
        start = time.monotonic()
        raw = inference.local_completion(facts, call, int(self.port), actions=True)
        reply = inference.parse_choice(raw, ('proceed', 'hold', 'return_base'))
        expected, reason, _ = inference.CHOICES[rule(facts)]
        if reply != expected:
            raise inference._Failed('규칙과 다른 로컬 행동을 거절함')
        answer = (reply, reason)
        if not call.aborted:
            self.last_local = dict(facts=facts, verdict=answer[0], reason=answer[1],
                                   finished_mono=time.monotonic(),
                                   elapsed_ms=round((time.monotonic() - start) * 1000, 1))
        return answer

    def update(self, context):
        facts = dict(internet_ok=self.internet, cctv_ok=context['cctv_ok'],
                     at_base=context['at_base'], has_mission=bool(context['mission_id']),
                     has_candidate=bool(context['candidate_id']), phase=context.get('phase') or 'none')
        name = rule(facts)
        decision, reason = inference.CHOICES[name][:2]
        result = dict(internet_ok=self.internet, api=decision, api_reason='sim:' + name,
                      local=decision, local_reason=reason)
        if self.remote:
            remote = self.remote.update(
                context if self.local_up else dict(context, advice_allowed=False),
                simulated_internet=self.internet,
                api_enabled=self.haiku and self.api_up)
            result.update(local=remote['local'], local_reason=remote['local_reason'])
            result.update(api=remote['api'], api_reason=remote['api_reason'])
        for side, enabled in [('api', self.internet and self.api_up), ('local', self.local_up)]:
            if not enabled:
                result.update({side: 'unavailable', side + '_reason': 'sim:offline'})
        return result

    def close(self):
        if self.remote:
            self.remote.close()

    def link_ok(self, mono):
        return self.armed and self.link_seen is not None and 0 <= mono - self.link_seen < NS

    def link(self, enabled, mono):
        if self.armed and not enabled:
            self.cancel_pending = True
        self.armed, self.link_seen = enabled, mono

    def check_link(self, bridge, now, mono):
        if self.armed and not self.link_ok(mono):
            self.link(False, mono)
        if self.cancel_pending:
            bridge.auto_off(now, mono)
            bridge.cancel(now, mono)
            self.cancel_pending = False


class Diagnostics:
    """Keep decision telemetry separate from the navigation result."""

    def __init__(self, node, sim):
        from std_msgs.msg import Bool, String
        self.node, self.sim = node, sim
        self.publisher = node.create_publisher(String, '/p0/decision', 10)
        self.last = None
        self.due = 0
        self.audit = None
        if os.getenv('P0_RESILIENCE') == '1':
            for name in ('heartbeat_up', 'nav_ready'):
                node.create_subscription(Bool, '/p0/' + name,
                                         lambda msg, key=name: setattr(sim, key, msg.data), 10)
            port = os.getenv('P0_AUDIT_PORT', '')
            if port.isdecimal() and 1024 <= int(port) <= 65535:
                from robot_mission.decision_feed import DecisionFeed
                self.audit = DecisionFeed(url='http://127.0.0.1:' + port, token='')
        for name in ('internet', 'api_up', 'local_up', 'camera_up'):
            node.create_subscription(Bool, '/p0/' + name,
                                     lambda msg, key=name: setattr(sim, key, msg.data), 10)
        node.create_subscription(Bool, '/p0/link_ok',
                                 lambda msg: sim.link(msg.data, time.monotonic_ns()), 10)

    def submit(self, event):
        from std_msgs.msg import String
        mono = time.monotonic_ns()
        obs = self.node.dual
        if self.audit:
            self.audit.submit(event)
        data = dict(event, sim=True, heartbeat_up=self.sim.heartbeat_up,
                    nav_ready=self.sim.nav_ready, link_ok=self.sim.link_ok(mono),
                    camera=obs.health(self.node.now(), mono),
                    observation_count=obs.cctv_count(self.node.now(), mono),
                    can_confirm=obs.receipt_ok(self.node.now(), mono),
                    local_backend='llama.cpp' if self.sim.local_llm else (
                        'on-demand' if self.sim.remote else 'rule'),
                    local_requests=self.sim.remote.local_requests if self.sim.remote else 0,
                    local_file=os.path.basename(os.getenv('ONBOARD_MODEL_FILE', '')),
                    last_local=self.sim.last_local if event['local'] != 'unavailable' else None,
                    model=inference.API_MODEL if self.sim.haiku else (
                        'local-only' if self.sim.local_llm else 'simulated'))
        raw = json.dumps(data, ensure_ascii=False, sort_keys=True)
        if self.last != raw or mono >= self.due:
            self.publisher.publish(String(data=raw))
            self.last, self.due = raw, mono + NS

    def close(self):
        if self.audit:
            self.audit.close()
