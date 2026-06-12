import rclpy
from rclpy.node import Node

class GridMap(Node):

    def __init__(self):

        super().__init__('grid_map_node')

        self.grid_map = [
        [0,0,0,0,0,0],
        [0,1,0,1,0,1],
        [0,0,0,0,0,0],
        [0,1,0,1,0,1],
        [0,0,0,0,0,0],
        [0,1,0,1,0,1],
        [0,1,0,1,0,1],
        [0,0,0,0,0,0],
        [0,1,0,1,0,1],
        [0,0,0,0,0,0]
        ]

        self.grid_size = 0.5

        self.start = (0, 0)
        self.goal = (5, 9)

        self.get_logger().info("Grid map initialized")
        self.get_logger().info(f"Start: {self.start}")
        self.get_logger().info(f"Goal: {self.goal}")

def main(args=None):

    rclpy.init(args=args)

    node = GridMap()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()

if __name__ == '__main__':
    main()