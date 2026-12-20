# Inputs from the network or a G-code parameter: a webhook error must never
# shut Klipper down; ARMS is lower case (audit of 0.12.2; the file: arms of
# the full plugin kept the case of a file name).
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

webhook, profiles = load("webhook", "profiles")


class CommandError(Exception):
    pass


class WebRequestError(CommandError):
    pass


class Printer:
    command_error = CommandError


class Request:
    error = WebRequestError


class SafeWebhook(unittest.TestCase):
    def test_unexpected_error_becomes_request_error(self):
        def handler(wr):
            return {}["missing"]
        h = webhook.safe_webhook(Printer(), handler)
        with self.assertLogs(level="ERROR"):
            with self.assertRaises(WebRequestError) as e:
                h(Request())
        self.assertIn("KeyError", str(e.exception))

    def test_request_errors_pass(self):
        def handler(wr):
            raise wr.error("bad value")
        with self.assertRaises(WebRequestError) as e:
            webhook.safe_webhook(Printer(), handler)(Request())
        self.assertEqual(str(e.exception), "bad value")

    def test_result(self):
        self.assertEqual(webhook.safe_webhook(Printer(), lambda wr: 5)(
            Request()), 5)


class ReadLimit(unittest.TestCase):
    def test_read_limit(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "big.json")
        with open(p, "w") as f:
            f.truncate(profiles.MAX_READ + 1)
        with self.assertRaises(profiles.ProfileError) as e:
            profiles.read(p)
        self.assertIn("larger than", str(e.exception))


class Arms(unittest.TestCase):
    def test_case(self):
        verify = load("verify")
        self.assertEqual(verify.arm_name(" OFF "), "off")
        self.assertEqual(verify.arm_name("H1+h2"), "h1+h2")
        self.assertEqual(verify.arm_name("Zero"), "zero")
        # lower case all through: no arm keeps the case of a file name
        self.assertEqual(verify.arm_name("FILE: Static-X.json"),
                         "file: static-x.json")


if __name__ == "__main__":
    unittest.main()
