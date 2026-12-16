"""Offline operator acknowledgement. Never issues a command or changes past outcomes."""
import argparse
import json
import os
from pathlib import Path
import time


def reconcile(path, operation_id):
    data = json.loads(path.read_text())
    operations = data["operations"]
    if not operations or operations[-1]["operation_id"] != operation_id:
        raise ValueError("The supplied ID must match the latest task")
    if any(op["state"] in ("QUEUED", "RUNNING", "CANCELING") for op in operations):
        raise ValueError("An active task cannot be reconciled; let the skill process restart first")
    if not data.get("recovery_required") and not data.get("carrying"):
        raise ValueError("No unresolved task or tracked object")
    data.setdefault("reconciliations", []).append(dict(operation_id=operation_id,
        confirmed_empty_at=time.time(), previous_handle=data.get("carrying")))
    data.update(recovery_required=False, carrying=None)
    temp = path.with_suffix(".reconcile.tmp")
    with temp.open("x") as stream:
        json.dump(data, stream, allow_nan=False, ensure_ascii=False)
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("journal", type=Path)
    parser.add_argument("operation_id")
    parser.add_argument("--stack-off-arm-idle-tool-empty", required=True, action="store_true")
    args = parser.parse_args()
    reconcile(args.journal, args.operation_id)
