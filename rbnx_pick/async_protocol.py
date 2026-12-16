"""Executor async wire adapter; persistent task states retain their full detail."""

from .wire import dumps


def operation_key(run_id="", operation_id=""):
    run_id, operation_id = run_id.strip(), operation_id.strip()
    if run_id and operation_id and run_id != operation_id:
        raise ValueError("INVALID_ARGUMENT: run_id and operation_id disagree")
    return run_id or operation_id


def operation_fields(operation):
    original = operation.get("state", "OUTCOME_UNKNOWN")
    state = {"QUEUED": "PENDING", "CANCELING": "RUNNING"}.get(original, original)
    if state not in {"PENDING", "RUNNING", "SUCCEEDED", "FAILED", "CANCELED", "TIMEOUT", "PAUSED"}:
        state = "FAILED"
    error = operation.get("error") or {}
    detail = ": ".join(str(value) for value in (error.get("code"), error.get("message")) if value)
    if not detail:
        detail = original if state != original else operation.get("stage", original)
    if original == "OUTCOME_UNKNOWN" and not detail.startswith("OUTCOME_UNKNOWN"):
        detail = "OUTCOME_UNKNOWN: " + detail
    if operation.get("replayed"):
        detail = "HISTORICAL_RESULT: existing operation, no new action started. " + detail
    return {
        "ok": True,
        "message": "",
        "result_json": dumps(operation),
        "run_id": operation.get("operation_id", ""),
        "state": state,
        "detail": detail,
    }
