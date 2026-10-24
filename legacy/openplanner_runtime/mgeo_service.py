import json
import sys
import rclpy
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('runtime_manager_mgeo_command')
try:
    client = node.create_client(Trigger, '/mgeo/' + sys.argv[1])
    if not client.wait_for_service(timeout_sec=3):
        print(json.dumps({'ok': False, 'error': 'MGeo service unavailable'}))
    else:
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        result = future.result() if future.done() else None
        print(json.dumps({'ok': bool(result and result.success), 'error': result.message if result else 'MGeo service timed out'}))
finally:
    node.destroy_node()
    rclpy.shutdown()
