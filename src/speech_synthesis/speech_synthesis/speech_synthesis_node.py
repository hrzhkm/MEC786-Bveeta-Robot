import subprocess
import sys

import rclpy
from rclpy.node import Node
from sound_play_msgs.msg import SoundRequest
from std_msgs.msg import String


class VoiceNode(Node):
    def __init__(self):
        super().__init__('voice_node')
        self.publisher = self.create_publisher(SoundRequest, '/robotsound', 10)
        self.create_subscription(
            String, '/speech_synthesis/text', self.receive_text, 10)
        if self.declare_parameter('speak_on_startup', True).value:
            self.timer = self.create_timer(2.0, self.say_phrase)

    def say_phrase(self):
        self.timer.cancel()
        self.speak("Hi, I'm your robot assistant. Where should I go first?")

    def receive_text(self, message):
        phrase = message.data.strip()
        if phrase:
            self.speak(phrase)

    def speak(self, phrase):
        msg = SoundRequest()
        msg.sound = SoundRequest.SAY
        msg.command = SoundRequest.PLAY_ONCE
        msg.arg = phrase
        msg.arg2 = 'voice_kal_diphone'
        msg.volume = 1.0
        if sys.platform == 'darwin':
            try:
                subprocess.run(['/usr/bin/say', msg.arg], check=True, timeout=30)
            except (OSError, subprocess.SubprocessError) as error:
                self.get_logger().error(f'Speech failed: {error}')
                return
        else:
            self.publisher.publish(msg)
        self.get_logger().info(f'Speaking: {msg.arg}')


def main(args=None):
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
