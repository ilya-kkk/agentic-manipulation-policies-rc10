from pathlib import Path
p=Path('/tmp/rc10-controller-goals.jsonl')
if p.exists():
 with p.open('rb') as f:
  assert f.seek(0,2)>=160533
  f.seek(160533); print(f.read().decode(),end='')
else: assert 160533==0