"""Print the C mission node's own published decision. No second judge or feed."""
import json


def decision(data):
    if not isinstance(data, dict) or data.get('env') != 'gazebo' or 'storage_failure' in data:
        return None
    event = data.get('onboard_decision')
    if not isinstance(event, dict) or not event.get('action'):
        return None
    # The bridge can advance between inference and publication. Keep the
    # decision's own mission ID and phase, not the latest navigation phase.
    return {key: event.get(key) for key in (
        'mission_id', 'phase', 'action', 'api', 'local', 'internet_ok', 'cctv_ok')}


def main():
    import rclpy
    from std_msgs.msg import String
    from robot_mission.mission_node import STATE_TOPIC

    rclpy.init()
    node = rclpy.create_node('c_mission_advice')

    def report(msg):
        event = None
        if node.count_publishers(STATE_TOPIC) == 1:
            try:
                event = decision(json.loads(msg.data))
            except ValueError:
                pass
        print(json.dumps(event, ensure_ascii=False), flush=True)

    node.create_subscription(String, STATE_TOPIC, report, 1)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
