"""Check the V2 board's physical key wiring and safety callbacks."""
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BOARD = ROOT / "main/boards/s3-robot-v2/s3_robot_v2_board.cc"


class V2BootBindings(unittest.TestCase):
    def test_gpio0_is_stop_only(self):
        board = BOARD.read_text(encoding="utf-8")
        down = board.split("boot_button_->OnPressDown(", 1)[1].split("});", 1)[0]
        for stop in ("StopBoardGreenFollow()", "ExploreRunner::Instance().Stop()",
                     "SpeechMotion::Instance().Abort()", "motor_->Stop()"):
            self.assertIn(stop, down)
        self.assertNotIn("boot_button_->OnClick(", board)
        self.assertNotIn("boot_button_->OnDoubleClick(", board)
        self.assertNotIn("QueueConversationKey", down)

    def test_adc_actions(self):
        board = BOARD.read_text(encoding="utf-8")
        double, single = board.split("if (double_click) {", 1)[1].split("} else {", 1)
        self.assertIn("SetOutputVolume(60)", double)
        self.assertNotIn("HandleConversationKey", double)
        self.assertIn("app.HandleConversationKey(state)", single.split("}", 1)[0])
        self.assertIn("QueueConversationKey(state, event == Event::Double)", board)
