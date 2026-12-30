#!/usr/bin/env python3
"""
로봇 카메라 영상에서 안전모 미착용 확정인 사람 머리 위에 라벨을 그린다 (Pi 에서 실행, 대시보드 CCTV 칸에 보임).

입력  /camera/image_raw/compressed  /perception/observations      출력  /cctv/image_raw/compressed
B 관측에는 머리 위치가 없고 사람 박스만 있어 박스 위쪽 가운데에 붙인다.
shortcut: 대시보드의 CCTV 칸을 빌려 씀, 실물 CCTV 를 같이 보여 줄 때는 전용 칸(D)이 필요
"""
import io

from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
TEXT, NOT_WORN = ' 안전모 미착용 ', 2       # PpeState.msg
SAME_SEC = 0.002    # B 가 촬영 시각을 소수로 바꿔 내서 ns 까지는 안 맞음 (30 fps 간격은 0.033)


def draw_labels(image, boxes):
    """PIL 영상에 [(x, y, 폭, 높이), …] 사람마다 머리 위 라벨을 그린다."""
    pen, font = ImageDraw.Draw(image), ImageFont.truetype(FONT, 20)
    width = pen.textlength(TEXT, font)
    for x, y, w, h in boxes:
        left = min(max(0, x + (w - width) / 2), image.width - width)
        top = max(0, y - 30)
        pen.rectangle((left, top, left + width, top + 28), fill=(215, 25, 25))
        pen.text((left, top - 1), TEXT, font=font, fill=(255, 255, 255))


def nearest(frames, t):
    """촬영 시각이 t 인 영상 (frames = {시각: 영상}). 없으면 None."""
    key = min(frames, key=lambda k: abs(k - t), default=None)
    return frames[key] if key is not None and abs(key - t) < SAME_SEC else None


def main():
    from project_robot_interfaces.msg import TargetObservationArray
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    rclpy.init()
    node = rclpy.create_node('robot_label_view')
    pub = node.create_publisher(CompressedImage, '/cctv/image_raw/compressed', 1)
    frames, last = {}, None

    def seconds(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_image(m):
        frames[seconds(m)] = m
        if len(frames) > 90:                # 30 fps 로 3 초
            frames.pop(next(iter(frames)))

    def on_people(m):
        nonlocal last
        frame = nearest(frames, seconds(m))
        if frame is None or frame is last:
            return
        last = frame
        image = Image.open(io.BytesIO(bytes(frame.data))).convert('RGB')
        draw_labels(image, [(o.bbox.x_offset, o.bbox.y_offset, o.bbox.width, o.bbox.height)
                            for o in m.observations
                            if o.helmet.confirmed_state == NOT_WORN and o.bbox.width])
        out = io.BytesIO()
        image.save(out, 'JPEG', quality=80)
        pub.publish(CompressedImage(header=frame.header, format='jpeg', data=out.getvalue()))
    node.create_subscription(CompressedImage, '/camera/image_raw/compressed', on_image,
                             qos_profile_sensor_data)
    node.create_subscription(TargetObservationArray, '/perception/observations', on_people, 10)
    print('라벨 켜짐. 끄기: Ctrl+C', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
