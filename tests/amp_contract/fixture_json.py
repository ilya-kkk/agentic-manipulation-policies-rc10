"""Read exactly one expected JSON object from a successful evaluator command.

ROS teardown diagnostics can follow the payload. Keep stdout/stderr in
the original log; never accept missing or ambiguous measurement records.
The caller remains responsible for exit status and semantic validation.
"""
import json


def read_record(output, required):
    records = []
    for line in output.splitlines():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(row, dict) and set(required) <= row.keys():
            records.append(row)
    if len(records) != 1:
        raise ValueError(f"expected exactly one evaluator record with {tuple(required)}; found {len(records)}")
    return records[0]
