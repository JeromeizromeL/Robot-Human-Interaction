import io
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from interaction import ACTIVE, interactive, replay, transition


class SessionTests(unittest.TestCase):
    def test_global_exits_close_from_each_prompt(self):
        exits = {"stop": "stopped", "staff": "handoff", "timeout": "expired", "no": "declined"}
        for state in ACTIVE:
            for event, expected in exits.items():
                with self.subTest(state=state, event=event):
                    final, _ = transition(state, event)
                    self.assertEqual(expected, final)
                    with self.assertRaisesRegex(ValueError, "closed"):
                        transition(final, "yes")

    def test_consent_required_before_answering(self):
        for state in ("consent", "retry_consent"):
            for event in ("hours", "directions"):
                with self.assertRaisesRegex(ValueError, "Choose"):
                    transition(state, event)

    def test_repeated_uncertainty_always_offers_handoff(self):
        for state in ("consent", "request"):
            retry, _ = transition(state, "unclear")
            self.assertEqual("retry_" + state, retry)
            self.assertEqual("handoff", transition(retry, "unclear")[0])

    def test_live_invalid_event_is_recoverable(self):
        out = io.StringIO()
        with patch("builtins.input", side_effect=["hours", "yes", "hours"]), redirect_stdout(out):
            interactive()
        self.assertIn("Choose one", out.getvalue())
        self.assertIn("[answered]", out.getvalue())

    def test_examples(self):
        files = sorted(Path(__file__).with_name("scenarios").glob("*.txt"))
        self.assertTrue(files)
        for path in files:
            with self.subTest(file=path.name), redirect_stdout(io.StringIO()):
                replay(path.read_text(encoding="utf-8").splitlines())

    def test_bad_scenarios(self):
        cases = [
            (["# hi", "", "yes stopped"], "Line 3 expected stopped, got request"),
            (["yes"], "ended early"),
            (["hours"], "Line 1 in consent"),
            (["yes", "hours", "yes"], "Line 3 in answered"),
            (["yes request bad"], "Line 1 needs"),
        ]
        for lines, error in cases:
            with self.subTest(lines=lines), redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(ValueError, error):
                    replay(lines)


if __name__ == "__main__":
    unittest.main()
