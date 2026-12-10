from pathlib import Path
p=Path('/tmp/rc10-controller-goals.jsonl')
print(p.stat().st_size if p.exists() else 0)