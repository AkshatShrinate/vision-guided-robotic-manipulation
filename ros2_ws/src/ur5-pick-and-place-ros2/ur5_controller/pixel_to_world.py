import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class PixelToWorld(Node):
    def __init__(self):
        super().__init__('pixel_to_world')

        self.table_z = 0.515

        self.sub = self.create_subscription(
            String,
            '/detected_objects_with_ids',
            self.detection_callback,
            10
        )

        self.pub = self.create_publisher(
            String,
            '/box_world_poses',
            10
        )

        self.get_logger().info(
            'Pixel-to-world node started using overhead camera calibration.'
        )

    def detection_callback(self, msg):
        try:
            objects = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error('Invalid detection JSON')
            return

        world_objects = []

        for obj in objects:
            if obj.get('type') != 'cube' or not obj.get('visible', False):
                continue

            u = float(obj['pixel_x'])
            v = float(obj['pixel_y'])

            x = 0.45 - (v - 139.0) / 490.0
            y = -0.10 - (u - 688.0) / 490.0

            result = {
                'id': obj['id'],
                'color': obj['color'],
                'x': round(x, 4),
                'y': round(y, 4),
                'z': self.table_z
            }

            world_objects.append(result)

        out = String()
        out.data = json.dumps(world_objects)
        self.pub.publish(out)

        for obj in world_objects:
            self.get_logger().info(
                f"Cube ID {obj['id']}: "
                f"X={obj['x']:.4f}, Y={obj['y']:.4f}, Z={obj['z']:.4f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = PixelToWorld()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
