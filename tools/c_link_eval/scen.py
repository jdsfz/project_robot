import math, os, subprocess, sys, threading, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'gazebo_eval'))
import position_eval as pe
import rclpy
from rclpy.executors import SingleThreadedExecutor
O = os.environ.get('OUT', os.path.expanduser('~/ppe_runs/c_link_eval')) + '/'
def log(m):
    print(m, flush=True); open(O + 'steps.log', 'a').write(m + '\n')
def svc(name):
    r = subprocess.run(['ros2', 'service', 'call', name, 'std_srvs/srv/Trigger'], capture_output=True, text=True)
    return r.stdout.strip().split('Trigger_Response')[-1]
def mark(t):
    open(O + 'mission.log', 'a').write(f'=== {t}\n')
rclpy.init()
node = rclpy.create_node('scen', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
rec = pe.Recorder(node)
ex = SingleThreadedExecutor(); ex.add_node(node)
threading.Thread(target=ex.spin, daemon=True).start()
W = {w['name']: w for w in pe.world.WORKERS}
pe.set_pose('raspbot', -1.6, 2.9, 0.0, z=0.01)
for k, n in enumerate(['worker1_helmet', 'worker3_helmet', 'worker4_no_helmet']):
    pe.set_pose(n, *pe.PARK[k], W[n]['yaw'])
pe.set_pose('worker2_no_helmet', 2.0, 2.6, W['worker2_no_helmet']['yaw'])
time.sleep(3)
while rec.odom is None: time.sleep(0.5)
rec.publish_map_odom(pe.model_pose('raspbot'))
time.sleep(12)
mode = sys.argv[1]
if mode == 'kill':
    log('S1 approve: ' + svc('/mission_demo/approve')); time.sleep(5)
    log('S1 perception 종료 (moving 중)'); mark('PERCEPTION_KILLED')
    subprocess.run(['pkill', '-f', 'perception_node']); time.sleep(10)
    log('S1 cancel: ' + svc('/mission_demo/cancel'))
elif mode == 'empty':
    pe.set_pose('worker2_no_helmet', *pe.PARK[0], W['worker2_no_helmet']['yaw']); time.sleep(8)
    log('S2 빈 목록(사람 없음) approve: ' + svc('/mission_demo/approve'))
elif mode == 'cam':
    log('S3 approve: ' + svc('/mission_demo/approve')); time.sleep(5)
    log('S3 카메라 영상 끊김 (relay 종료, moving 중)'); mark('CAMERA_CUT')
    subprocess.run(['pkill', '-f', 'relay.py']); time.sleep(12)
    log('S3 cancel: ' + svc('/mission_demo/cancel'))
elif mode == 'lat':
    from project_robot_interfaces.msg import TargetObservationArray
    from rclpy.qos import qos_profile_sensor_data
    import statistics
    lat = []; n_obs = []
    def cb(m):
        now = node.get_clock().now().nanoseconds
        st = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        lat.append((now - st) / 1e9); n_obs.append(len(m.observations))
    from robot_mission.observation_reader import OBSERVATION_QOS
    node.create_subscription(TargetObservationArray, '/perception/observations', cb, OBSERVATION_QOS)
    time.sleep(60)
    lat.sort()
    q = lambda p: lat[min(len(lat) - 1, int(p * len(lat)))]
    log(f'LAT frames={len(lat)} 평균={statistics.mean(lat):.3f}s 중앙값={statistics.median(lat):.3f}s p95={q(.95):.3f}s p99={q(.99):.3f}s 최대={lat[-1]:.3f}s 최소={lat[0]:.3f}s 관측있는프레임={sum(1 for x in n_obs if x)}')
elif mode == 'restart':
    log('S4 approve: ' + svc('/mission_demo/approve')); time.sleep(5)
    log('S4 B 재시작: 종료'); mark('B_RESTART_KILL')
    subprocess.run(['pkill', '-f', 'perception_node']); time.sleep(3)
    env = dict(__import__('os').environ)
    subprocess.Popen('ros2 launch robot_perception perception.launch.py image_topic:=/camera/image_relay > ' + O + 'perception2.log 2>&1', shell=True, env=env)
    time.sleep(40)
    log('S4 B 재시작 후 40초')
    log('S4 cancel: ' + svc('/mission_demo/cancel'))
