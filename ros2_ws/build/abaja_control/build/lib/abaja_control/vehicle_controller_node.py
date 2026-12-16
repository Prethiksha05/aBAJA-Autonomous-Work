import rclpy
from rclpy.node import Node


class VehicleControllerNode(Node):
    """
    Legacy stub placeholder for VehicleControllerNode.

    This node is superseded by control_mux_node, which is the authoritative
    publisher of /control_cmd. This stub intentionally does NOT publish to
    /control_cmd to avoid overriding the mux output with zeros.

    Keep this node as a registered entry point so that autonomy_bringup.launch.py
    can launch it without a 'executable not found' error. It will simply spin
    idle until a real implementation replaces it.
    """

    def __init__(self):
        super().__init__('vehicle_controller_node')
        self.get_logger().warn(
            'VehicleControllerNode is a stub placeholder. '
            'Control authority belongs to control_mux_node (/control_cmd). '
            'This node is idle and will not publish any commands.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = VehicleControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
