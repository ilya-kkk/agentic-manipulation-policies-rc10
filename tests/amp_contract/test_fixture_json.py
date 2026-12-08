import unittest
from fixture_json import read_record


class RecordTests(unittest.TestCase):
    def test_ros_teardown_after_valid_record(self):
        text = '{"q":[0],"ready_open":true}\nThe following exception was never retrieved: cannot use Destroyable because destruction was requested\n'
        self.assertEqual(read_record(text, ("q", "ready_open")), {"q":[0], "ready_open":True})

    def test_missing_and_duplicate_are_rejected(self):
        for text in ("warning only", '{"q":[0]}', '{"q":[0],"ready_open":true}\n{"q":[1],"ready_open":false}'):
            with self.subTest(text=text):
                with self.assertRaises(ValueError):
                    read_record(text, ("q", "ready_open"))


if __name__ == "__main__":
    unittest.main()
