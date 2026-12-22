"""Submit transport tasks to the FMS.

    ros2 run amr_fms submit_tasks PK1:DP3 PK3:DP1 PK2:DP2      # pickup:dropoff[:priority]
"""
import sys

import rclpy
from amr_interfaces.srv import SubmitTask


def main():
    rclpy.init()
    node = rclpy.create_node('submit_tasks')
    cli = node.create_client(SubmitTask, '/fms/submit_task')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('FMS not running (/fms/submit_task not found)')
        return 1
    for arg in sys.argv[1:]:
        parts = arg.split(':')
        req = SubmitTask.Request(pickup=parts[0], dropoff=parts[1],
                                 priority=int(parts[2]) if len(parts) > 2 else 0)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        r = fut.result()
        print(f'{arg}: {"accepted " + r.task_id if r.accepted else "REJECTED: " + r.message}')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
