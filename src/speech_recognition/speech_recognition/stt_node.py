import queue

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sounddevice as sd
import sherpa_onnx
from huggingface_hub import snapshot_download


MODEL_REPO = "Scicom-intl/Tiny-Malaysian-STT-Transducer"
# Pinned: with "main", every launch calls the Hub and refetches when upstream changes.
MODEL_REVISION = "2468e86fe1110cf9ce546ec97a5923b30db9183e"
MODEL_SUBDIR = "streaming/320ms"  # 160ms = faster, less accurate; 640ms = slower, more accurate
SAMPLE_RATE = 16000


class SttNode(Node):
    def __init__(self):
        super().__init__("speech_recognition")

        self.publisher = self.create_publisher(String, "speech_recognition/text", 10)
        self.audio_queue = queue.Queue()

        # Downloads once (~50 MB) to the Hugging Face cache, then reuses it.
        d = snapshot_download(
            MODEL_REPO, revision=MODEL_REVISION, allow_patterns=f"{MODEL_SUBDIR}/*"
        ) + f"/{MODEL_SUBDIR}"
        self.recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
            encoder=f"{d}/encoder.int8.onnx",
            decoder=f"{d}/decoder.int8.onnx",
            joiner=f"{d}/joiner.int8.onnx",
            tokens=f"{d}/tokens.txt",
            num_threads=1,
            sample_rate=SAMPLE_RATE,
            feature_dim=80,
            decoding_method="greedy_search",
            enable_endpoint_detection=True,
            rule1_min_trailing_silence=2.4,  # silence before any words: drop
            rule2_min_trailing_silence=0.8,  # pause after words: sentence done
            rule3_min_utterance_length=20.0,
        )
        self.stream = self.recognizer.create_stream()

        self.audio_stream = sd.InputStream(
            samplerate=SAMPLE_RATE,
            blocksize=1600,  # 100 ms
            dtype="float32",
            channels=1,
            callback=self.audio_callback,
        )
        self.audio_stream.start()

        self.timer = self.create_timer(0.05, self.process_audio)
        self.get_logger().info("Listening. Speak into your microphone.")

    def audio_callback(self, indata, frames, time, status):
        self.audio_queue.put(indata[:, 0].copy())

    def process_audio(self):
        while not self.audio_queue.empty():
            self.stream.accept_waveform(SAMPLE_RATE, self.audio_queue.get())
            while self.recognizer.is_ready(self.stream):
                self.recognizer.decode_stream(self.stream)

            if self.recognizer.is_endpoint(self.stream):
                text = self.recognizer.get_result(self.stream).strip()
                self.recognizer.reset(self.stream)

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
    node = SttNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
