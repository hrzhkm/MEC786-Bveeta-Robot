import re

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sounddevice as sd
import torch
from neucodec import NeuCodec
from transformers import AutoModelForCausalLM, AutoTokenizer


MODEL_REPO = "Scicom-intl/Multilingual-TTS-1.7B-Base"
SAMPLE_RATE = 24000  # neucodec output rate


class TtsNode(Node):
    def __init__(self):
        super().__init__("speech_synthesis")

        # Any speaker name from https://huggingface.co/datasets/malaysia-ai/Multilingual-TTS
        self.speaker = self.declare_parameter("speaker", "husein").value
        self.device = "mps" if torch.backends.mps.is_available() else "cpu"

        # Downloads once (~7 GB) to the Hugging Face cache, then reuses it.
        self.tokenizer = AutoTokenizer.from_pretrained(MODEL_REPO)
        self.model = AutoModelForCausalLM.from_pretrained(
            MODEL_REPO,
            # bfloat16 halves memory (~3.5 GB) and time; float16 gives NaN on mps
            torch_dtype=torch.bfloat16 if self.device == "mps" else torch.float32,
        ).to(self.device).eval()
        self.codec = NeuCodec.from_pretrained("neuphonic/neucodec").eval()

        self.create_subscription(
            String, "/speech_synthesis/text", self.receive_text, 10)
        self.get_logger().info(f"Ready to speak on {self.device}.")

    def receive_text(self, message):
        phrase = message.data.strip()
        if not phrase:
            return

        prompt = f"<|im_start|>{self.speaker}: {phrase}<|speech_start|>"
        inputs = self.tokenizer(prompt, return_tensors="pt").to(self.device)
        with torch.no_grad():
            outputs = self.model.generate(
                **inputs,
                max_new_tokens=2048,
                do_sample=True,
                temperature=0.8,
                repetition_penalty=1.15,
            )
        generated = self.tokenizer.decode(outputs[0], skip_special_tokens=False)
        codes = [int(code) for code in re.findall(
            r"<\|s_(\d+)\|>", generated.split("<|speech_start|>")[1])]
        if not codes:
            self.get_logger().error(f"No audio generated for: {phrase}")
            return

        with torch.no_grad():
            waveform = self.codec.decode_code(torch.tensor(codes)[None, None])
        self.get_logger().info(f"Speaking: {phrase}")
        sd.play(waveform[0, 0].numpy(), SAMPLE_RATE, blocking=True)


def main(args=None):
    rclpy.init(args=args)
    node = TtsNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
