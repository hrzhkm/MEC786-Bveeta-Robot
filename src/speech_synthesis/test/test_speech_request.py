from types import SimpleNamespace
import subprocess
from unittest.mock import Mock, patch

from sound_play_msgs.msg import SoundRequest
from std_msgs.msg import String
from speech_synthesis.speech_synthesis_node import VoiceNode


def test_greeting_request():
    node = SimpleNamespace(publisher=Mock(), timer=Mock(), get_logger=Mock())
    node.speak = lambda phrase: VoiceNode.speak(node, phrase)
    with patch('speech_synthesis.speech_synthesis_node.sys.platform', 'linux'):
        VoiceNode.say_phrase(node)
    node.publisher.publish.assert_called_once()
    msg = node.publisher.publish.call_args.args[0]
    assert msg.sound == SoundRequest.SAY
    assert msg.command == SoundRequest.PLAY_ONCE
    assert msg.arg == "Hi, I'm your robot assistant. Where should I go first?"
    assert msg.arg2 == 'voice_kal_diphone'
    assert msg.volume == 1.0
    node.timer.cancel.assert_called_once()


def test_macos_speech():
    node = SimpleNamespace(publisher=Mock(), timer=Mock(), get_logger=Mock())
    node.speak = lambda phrase: VoiceNode.speak(node, phrase)
    with patch('speech_synthesis.speech_synthesis_node.sys.platform', 'darwin'), \
            patch('speech_synthesis.speech_synthesis_node.subprocess.run') as speak:
        VoiceNode.receive_text(node, String(data='Moving to Kitchen'))
    speak.assert_called_once_with(
        ['/usr/bin/say', 'Moving to Kitchen'], check=True, timeout=30)
    node.publisher.publish.assert_not_called()
    node.timer.cancel.assert_not_called()


def test_macos_speech_failure():
    node = SimpleNamespace(publisher=Mock(), timer=Mock(), get_logger=Mock())
    node.speak = lambda phrase: VoiceNode.speak(node, phrase)
    with patch('speech_synthesis.speech_synthesis_node.sys.platform', 'darwin'), \
            patch('speech_synthesis.speech_synthesis_node.subprocess.run',
                  side_effect=subprocess.CalledProcessError(1, 'say')):
        VoiceNode.say_phrase(node)
    node.get_logger.return_value.error.assert_called_once()
    node.get_logger.return_value.info.assert_not_called()
    node.timer.cancel.assert_called_once()
