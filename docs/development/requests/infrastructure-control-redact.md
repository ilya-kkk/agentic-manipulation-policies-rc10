# Запрос: redact в control.py

`agent/rc10_amp/control.py` принадлежит интегратору и в этой ветке не менялся. Реализация, которую нужно подключить, лежит в `agent/rc10_amp/security/redact.py`. Тест `tests/security/test_redact.py` проходит для неё и отдельно фиксирует текущие дыры `control.redact`.

## Дыра

Файл ключа OpenRouter — одна строка класса `sk-or-v1-` и url-safe хвост, без пробелов внутри. Control key — url-safe токен без префикса `sk-`. Значения в этот запрос не копировались.

Живой `amp-agent` получает `OPENROUTER_API_KEY_FILE`, а не `OPENROUTER_API_KEY`. `control.redact` читает секрет из окружения в момент импорта, поэтому точное совпадение в supervisor не работает.

При пустом `OPENROUTER_API_KEY` текущий `redact`:

- закрывает отдельный токен, который начинается с `sk-`;
- не закрывает `"sk-or-v1-..."` внутри JSON и форму `OPENROUTER_API_KEY=sk-or-v1-...`;
- не закрывает control key, в том числе после слова `Bearer`.

## Патч

```diff
--- a/agent/rc10_amp/control.py
+++ b/agent/rc10_amp/control.py
@@ -21,7 +21,7 @@
 SESSIONS = ART / "sessions"
 PORT = int(os.environ.get("AGENT_PORT", "8720"))
 MODELS = {"gemini-4-argon", "opus-5.5", "qwen3.8-flash"}
-SECRET = os.environ.get("OPENROUTER_API_KEY", "")
+from rc10_amp.security.redact import redact
 
 LOCK = threading.Lock()
 TASKS = {}
@@ -29,23 +29,6 @@
 SEQ = 0
 
 
-def redact(text):
-    if not isinstance(text, str):
-        return text
-    if SECRET and SECRET in text:
-        text = text.replace(SECRET, "[redacted]")
-    lowered = text.lower()
-    if "api_key" in lowered or "bearer " in lowered or "sk-" in lowered:
-        out = []
-        for token in text.split():
-            if token.lower().startswith("sk-") or token.lower().startswith("bearer"):
-                out.append("[redacted]")
-            else:
-                out.append(token)
-        text = " ".join(out)
-    return text
-
-
 def clip(value, limit):
     if isinstance(value, str):
         value = redact(value)
@@ -187,14 +170,14 @@
             "id": self.id, "instruction": self.instruction, "model": self.model or os.environ.get("AMP_MODEL", "qwen3.8-flash"),
             "status": self.status, "started": self.started, "ended": self.ended,
             "elapsed_s": round((self.ended or time.time()) - self.started, 3),
-            "episode": self.episode, "error": self.error,
+            "episode": self.episode, "error": redact(self.error) if isinstance(self.error, str) else self.error,
             "llm_requests": self.llm_requests, "tool_calls": self.tool_calls,
             "input_tokens": self.input_tokens, "output_tokens": self.output_tokens,
             "cost_usd": self.cost, "motions": self.motions,
             "event_count": len(self.events),
             "runtime_status": self.status if self.ended else "running",
             "termination_reason": self.termination_reason, "evaluation_result": "not_evaluated",
-            "agent_report": self.report, "limit": self.limit,
+            "agent_report": redact(self.report) if isinstance(self.report, str) else self.report, "limit": self.limit,
             "final_episode": self.final_episode, "runtime_totals": self.totals,
         }
 
```

Пока патч не принят, supervisor ведёт себя по-старому. `dashboard/sessions.py` режет только отдельный токен `sk-` или `bearer` и control key тоже не знает. Этот файл принадлежит Agent 6 и здесь не менялся.
