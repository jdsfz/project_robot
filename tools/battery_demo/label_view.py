#!/usr/bin/env python3
"""
CCTV 영상에 B 의 인식 결과를 박스와 글자로 그려 다시 낸다 (대시보드의 CCTV 칸에 보이려고).

입력  /cctv/image_raw  /perception/cctv/observations      출력  /cctv/labeled
빨강 = 미착용 확정, 초록 = 착용 확정, 회색 = 아직 모름. 인식이 끊기면 영상도 멈춰 대시보드에 '단절'로 보인다.
"""
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).parent))
from record import FONT  # noqa: E402

UNKNOWN, WORN, NOT_WORN = 0, 1, 2       # PpeState.msg
LOOK = {UNKNOWN: ('확인 중', (120, 120, 120)), WORN: ('착용', (20, 140, 40)),
        NOT_WORN: ('미착용', (215, 25, 25))}


def draw_labels(image, people):
    """PIL 영상에 [(번호, 확정 상태, (x, y, 폭, 높이)), …] 를 그린다. 폭이 0 이면 박스가 없는 것."""
    pen, font = ImageDraw.Draw(image), ImageFont.truetype(FONT, 18)
    for track, state, (x, y, w, h) in people:
        if not w or not h:
            continue
        text, color = LOOK.get(state, LOOK[UNKNOWN])
        pen.rectangle((x, y, x + w, y + h), outline=color, width=3)
        at = (x, max(0, y - 24))
        text = f' {text} #{track} '
        pen.rectangle((*at, at[0] + pen.textlength(text, font), at[1] + 24), fill=color)
        pen.text(at, text, font=font, fill=(255, 255, 255))


def main():
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy
    from sensor_msgs.msg import Image as ImageMsg
    rclpy.init()
    node = rclpy.create_node('cctv_label_view')
    pub = node.create_publisher(ImageMsg, '/cctv/labeled', 10)
    frames = {}                         # 촬영 시각 → 영상. 관측의 시각과 같은 영상에만 그려야 박스가 안 밀림

    def on_image(m):
        frames[m.header.stamp.sec, m.header.stamp.nanosec] = m
        if len(frames) > 45:            # 15 Hz 로 3 초
            frames.pop(next(iter(frames)))

    def on_people(m):
        frame = frames.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if frame is None or frame.encoding != 'rgb8':
            return
        image = Image.frombytes('RGB', (frame.width, frame.height), bytes(frame.data), 'raw',
                                'RGB', frame.step)
        draw_labels(image, [(o.track_id, o.helmet.confirmed_state,
                             (o.bbox.x_offset, o.bbox.y_offset, o.bbox.width, o.bbox.height))
                            for o in m.observations])
        pub.publish(ImageMsg(header=frame.header, height=frame.height, width=frame.width,
                             encoding='rgb8', step=frame.width * 3, data=image.tobytes()))
    node.create_subscription(ImageMsg, '/cctv/image_raw', on_image, 10)
    node.create_subscription(TargetObservationArray, '/perception/cctv/observations', on_people, 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
