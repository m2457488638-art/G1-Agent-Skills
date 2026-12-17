import unittest
from protocol import check


class ProtocolTest(unittest.TestCase):
    def test_rejections(self):
        for phase, action, token, review in [
            ("aligned", "grasp", "old", "ok"),
            ("aligned", "grasp", "new", ""),
            ("lifted", "release", "new", ""),
            ("finished", "release", "new", "ok"),
            ("observed", "prepare", "new", ""),
        ]:
            with self.subTest(phase=phase, action=action), self.assertRaises(
                ValueError
            ):
                check(
                    dict(phase=phase, token="new"),
                    dict(action=action, token=token, review=review, target_y=-1.0),
                )

    def test_continue(self):
        check(
            dict(phase="lifted", token="new"),
            dict(action="transport", token="new", review="held"),
        )
        check(dict(phase="fault"), dict(action="stop", confirm_close="关闭仿真"))

    def test_persistent(self):
        for phase, action in [
            ("finished", "observe"),
            ("finished", "place"),
            ("observed", "place"),
            ("lifted", "release"),
            ("over_target", "center"),
            ("aligned", "retreat"),
        ]:
            check(
                dict(phase=phase, token="a"),
                dict(action=action, token="a", review="ok", xy=[370, -150]),
            )
        for phase, action in [
            ("ready", "stop"),
            ("finished", "stop"),
            ("lifted", "place"),
            ("left_lifted", "place"),
            ("aligned", "place"),
        ]:
            with self.assertRaises(ValueError):
                check(
                    dict(phase=phase, token="a"),
                    dict(action=action, token="a", xy=[370, -150]),
                )

    def test_setup_bounds(self):
        state = dict(phase="ready", token="new")
        for xy in [(230, -330), (460, 330), (244, 3), (330, -50)]:
            check(state, dict(action="place", xy=xy, token="new"))
        for xy in [(229, 0), (461, 0), (300, -331), (300, 331)]:
            with self.assertRaises(ValueError):
                check(state, dict(action="place", xy=xy, token="new"))

    def test_left_delivery(self):
        for phase, action in [
            ("observed", "left_view"),
            ("left_lifted", "target"),
            ("left_targeted", "transport"),
            ("left_over_target", "release"),
        ]:
            check(
                dict(phase=phase, token="t"),
                dict(action=action, token="t", review="ok"),
            )
        with self.assertRaises(ValueError):
            check(
                dict(phase="left_lifted", token="t"),
                dict(action="transport", token="t", review="ok"),
            )
