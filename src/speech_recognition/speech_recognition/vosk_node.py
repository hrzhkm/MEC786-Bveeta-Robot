import json
import queue
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sounddevice as sd
from vosk import Model, KaldiRecognizer


MODEL_PATH = str(Path("~/vosk_models/vosk-model-small-en-us-0.15").expanduser())


class VoskNode(Node):
    def __init__(self):
        super().__init__("vosk_speech_recognition")

        self.publisher = self.create_publisher(String, "speech_recognition/text", 10)
        self.audio_queue = queue.Queue()

        self.model = Model(MODEL_PATH)
        self.recognizer = KaldiRecognizer(self.model, 16000)

        self.audio_stream = sd.RawInputStream(
            samplerate=16000,
            blocksize=8000,
            dtype="int16",
            channels=1,
            callback=self.audio_callback,
        )
        self.audio_stream.start()

        self.timer = self.create_timer(0.05, self.process_audio)
        self.get_logger().info("Listening. Speak into your microphone.")

    def audio_callback(self, indata, frames, time, status):
        self.audio_queue.put(bytes(indata))

    def process_audio(self):
        while not self.audio_queue.empty():
            data = self.audio_queue.get()

            if self.recognizer.AcceptWaveform(data):
                result = json.loads(self.recognizer.Result())
                text = result.get("text", "")

                if text:
                    msg = String()
                    msg.data = text
                    self.publisher.publish(msg)
                    self.get_logger().info(f"Heard: {text}")

    def destroy_node(self):
        self.audio_stream.stop()
        self.audio_stream.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VoskNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

