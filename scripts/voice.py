#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SpeechRecognitionNode(Node):

    def __init__(self):
        super().__init__('speech_recog')

        # Create subscription: (msg_type, topic, callback, qos_profile/depth)
        self.subscription = self.create_subscription(
            String, '/speech_recognition/final_result', self.speech_callback, 10
        )
        self.get_logger().info('Speech recognition node initialized.')

    def speech_callback(self, msg):
        talk = msg.data
        self.get_logger().info(f'print what I say: {talk}')


def main(args=None):
    rclpy.init(args=args)
    node = SpeechRecognitionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()