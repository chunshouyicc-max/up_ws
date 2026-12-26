import sys
import rclpy
from rclpy.node import Node
from interface.srv import Relocalize, IsValid


def main():
    rclpy.init()
    node = Node('br_initialize')
    try:
        req = Relocalize.Request()
        req.pcd_path = node.declare_parameter('pcd', '').value
        values = node.declare_parameter('initial', [0.0]*6).value
        req.x, req.y, req.z, req.roll, req.pitch, req.yaw = values
        def call(kind, name, data):
            client = node.create_client(kind, '/localizer/' + name)
            if not client.wait_for_service(timeout_sec=15):
                raise RuntimeError('Missing service ' + name)
            future = client.call_async(data)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            if not future.done():
                raise RuntimeError('Timeout ' + name)
            return future.result()
        result = call(Relocalize, 'relocalize', req)
        if not result.success:
            raise RuntimeError(result.message)
        check = node.create_client(IsValid, '/localizer/relocalize_check')
        if not check.wait_for_service(timeout_sec=5):
            raise RuntimeError('Missing localization status')
        for _ in range(40):
            import time
            time.sleep(0.25)
            future = check.call_async(IsValid.Request(code=0))
            rclpy.spin_until_future_complete(node, future, timeout_sec=1)
            if future.done() and future.result().valid:
                node.get_logger().info('Initial ICP accepted. Check field landmarks before use.')
                return
        sys.exit('No recent successful ICP')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
