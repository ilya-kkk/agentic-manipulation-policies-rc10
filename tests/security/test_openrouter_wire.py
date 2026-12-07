"""Static check of the OpenRouter wire. This test does not call the network."""

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MAIN = ROOT / "agent" / "rc10_amp" / "__main__.py"
ARCH = ROOT / "ARCHITECTURE.md"

# ARCHITECTURE.md, section "Модели": chat completions via a file key, not the AMP registry name.
EXPECTED = {
    "gemini-4-argon": {
        "served": "google/gemini-4-argon",
        "effort": {"reasoning_effort": "high"},
    },
    "opus-5.5": {
        "served": "anthropic/claude-opus-5.5",
        "effort": {"reasoning_effort": "high"},
    },
    "qwen3.8-flash": {
        "served": "qwen/qwen3.8-flash",
        "effort": {"reasoning": {"effort": "xhigh"}},
    },
}


def _choices(text: str) -> dict:
    module = ast.parse(text)
    for node in module.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "CHOICES" for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError("CHOICES not found")


class OpenRouterWireTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = MAIN.read_text()
        cls.choices = _choices(cls.text)

    def test_reasoning_fields_match_the_architecture_model_section(self):
        for name, expect in EXPECTED.items():
            self.assertEqual(self.choices[name]["served"], expect["served"])
            self.assertEqual(self.choices[name]["effort"], expect["effort"])

    def test_models_file_uses_chat_completions_wire_and_not_the_registry_name(self):
        self.assertIn("wire: openai-chat", self.text)
        self.assertIn("api_key_env: OPENROUTER_API_KEY", self.text)
        self.assertIn("rc10-openrouter:", self.text)
        self.assertIn('get_model("rc10-openrouter")', self.text)
        for served in (item["served"] for item in EXPECTED.values()):
            self.assertNotIn(f'get_model("{served}")', self.text)
            self.assertNotIn(f"get_model('{served}')", self.text)

    def test_install_effort_adds_the_body_field_for_the_served_id(self):
        self.assertIn('body.pop("chat_template_kwargs", None)', self.text)
        self.assertIn("if self.model == served:", self.text)
        self.assertIn("body.update(effort)", self.text)
        self.assertIn("append_bridge_notes(body)", self.text)

    def test_flow_diagram_still_names_kimi(self):
        diagram = ARCH.read_text().split("## Что взято", 1)[0]
        self.assertIn("Kimi", diagram)


if __name__ == "__main__":
    unittest.main()
