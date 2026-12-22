#!/usr/bin/env python3
"""
실제 B 시연 실행(run.sh auto, BAG=1)의 증거 검사: 임무가 실제 B 의 관측으로 열렸는지.

  python3 test/C/check_real_b.py <OUT 폴더>      (iso_sim.sh real-b 가 부름)

auto.py 는 C 흐름만 본다. 여기서는 rosbag 에서 완료된 임무의 observation_id 를 B 가 낸
/perception/observations 안에서 찾고, 그 관측이 CAMERA_OK·미착용 확정·위치 유효였는지 본다.
종료 코드 0 = 확인됨, 1 = 아님.
"""
import json
from pathlib import Path
import sys

from project_robot_interfaces.msg import PpeState, TargetObservation, TargetObservationArray
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import String

OBS, STATE = '/perception/observations', '/mission_demo/mission_state'


def main(out):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(out / 'bag'), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    seen, frames, status, done = {}, 0, {}, None
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == OBS:
            m = deserialize_message(raw, TargetObservationArray)
            frames += 1
            status[m.source_status] = status.get(m.source_status, 0) + 1
            for o in m.observations:
                seen[o.observation_id] = (m, o)
        elif topic == STATE:
            s = json.loads(deserialize_message(raw, String).data)
            if s.get('phase') == 'completed':
                done = s
    launch_real = 'use_fake_b=false' in (out / 'run_args.txt').read_text()
    result = {'b_frames': frames, 'source_status_counts': status, 'use_fake_b_false': launch_real}
    ok = False
    if done:
        oid = done.get('observation_id')
        result |= {'mission_id': done['mission_id'], 'observation_id': oid,
                   'found_in_b_output': oid in seen}
        if oid in seen:
            m, o = seen[oid]
            result |= {'camera_id': m.camera_id, 'session_id': m.session_id,
                       'position': [round(o.position.x, 2), round(o.position.y, 2)],
                       'position_valid': o.position_valid,
                       'confirmed_not_worn': o.helmet.confirmed_state == PpeState.NOT_WORN}
            ok = (launch_real and m.source_status == TargetObservationArray.SOURCE_CAMERA_OK
                  and o.track_state == TargetObservation.TRACK_TRACKED and o.position_valid
                  and result['confirmed_not_worn'])
    result['ok'] = ok
    text = json.dumps(result, ensure_ascii=False, indent=1)
    (out / 'real_b.json').write_text(text)
    print(text)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(Path(sys.argv[1])))
