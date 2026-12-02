"""Atlas RPC binding used by the trial. Contract IDs are fixed; instance IDs are configured."""

from __future__ import annotations

import asyncio
from datetime import timedelta
import json
import threading
import time
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamablehttp_client
from robonix_api import ATLAS
import yaml


PREFIX = {
    "arm": "robonix/primitive/arm",
    "gripper": "robonix/primitive/gripper",
    "hand": "robonix/primitive/hand",
    "description": "robonix/primitive/robot_description",
    "camera": "robonix/primitive/camera",
    "detector": "robonix/service/perception/object_detect_for_arm",
    "planner": "robonix/service/grasp_planning",
    "motion": "robonix/service/arm_manipulation",
}


def dumps(data):
    return json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


class AtlasClient:
    def __init__(self, provider, bindings):
        self.provider = provider
        self.bindings = bindings
        self.hand_stream = None
        self.topic_lock = threading.Lock()
        self.topic_streams = {}

    def topic_snapshot(self, group, method, message_type):
        key = (group, method)
        if key not in self.topic_streams:
            with self.topic_lock:
                if key not in self.topic_streams:
                    from rosidl_runtime_py.convert import message_to_ordereddict

                    contract = f"{PREFIX[group]}/{method}"
                    cap = ATLAS.find_unique_capability(
                        contract_id=contract,
                        provider_id=self.bindings[group],
                        transport="ros2",
                    )
                    edge = self.provider.connect_capability(cap, contract, "ros2")
                    cache = {"message": None, "stamp": 0.0}

                    def on_message(message):
                        cache.update(
                            message=message_to_ordereddict(message),
                            stamp=time.monotonic(),
                        )

                    try:
                        sub = self.provider.create_subscription(
                            contract,
                            topic=edge.endpoint,
                            msg_type=message_type,
                            callback=on_message,
                            qos="best_effort",
                            declare=False,
                        )
                    except Exception:
                        edge.close()
                        raise
                    self.topic_streams[key] = (cache, edge, sub)
        cache = self.topic_streams[key][0]
        deadline = time.monotonic() + 2
        while cache["message"] is None and time.monotonic() < deadline:
            time.sleep(0.02)
        if cache["message"] is None or time.monotonic() - cache["stamp"] > 2:
            raise ValueError("STALE_FEEDBACK: standard device topic is stale")
        return cache["message"]

    def hand_state(self):
        """Read the existing standard ROS hand stream without redefining it as RPC."""
        if self.hand_stream is None:
            with self.topic_lock:
                if self.hand_stream is None:
                    contract = f"{PREFIX['hand']}/state_joint"
                    cap = ATLAS.find_unique_capability(
                        contract_id=contract,
                        provider_id=self.bindings["hand"],
                        transport="ros2",
                    )
                    edge = self.provider.connect_capability(cap, contract, "ros2")
                    cache = {"stamp": 0.0, "joints": [], "moving": True}

                    def on_state(message):
                        now = time.time()
                        measured = [
                            {"name": item.name, "value": float(item.value)}
                            for item in message.joints
                        ]
                        previous = {
                            item["name"]: item["value"] for item in cache["joints"]
                        }
                        dt = now - cache["stamp"]
                        moving = (
                            not previous
                            or dt <= 0
                            or any(
                                abs(item["value"] - previous.get(item["name"], 10)) / dt
                                > 0.03
                                for item in measured
                            )
                        )
                        cache.update(stamp=now, joints=measured, moving=moving)

                    try:
                        sub = self.provider.create_subscription(
                            contract,
                            topic=edge.endpoint,
                            msg_type="hand/msg/JointState",
                            callback=on_state,
                            qos="best_effort",
                            declare=False,
                        )
                    except Exception:
                        edge.close()
                        raise
                    self.hand_stream = (cache, edge, sub)
        cache = self.hand_stream[0]
        deadline = time.monotonic() + 2
        while not cache["stamp"] and time.monotonic() < deadline:
            time.sleep(0.02)
        return {
            "joints": list(cache["joints"]),
            "moving": cache["moving"],
            "faults": [],
            "sampled_at_unix_s": cache["stamp"],
        }

    def close(self):
        for _, edge, _ in self.topic_streams.values():
            edge.close()
        self.topic_streams.clear()
        if self.hand_stream:
            self.hand_stream[1].close()
            self.hand_stream = None

    async def _call(self, group, method, arguments):
        target = self.bindings[group]
        contract = f"{PREFIX[group]}/{method}"
        cap = ATLAS.find_unique_capability(
            contract_id=contract, provider_id=target, transport="mcp"
        )
        # This call owns the edge lifetime. Avoid retaining closed edges in the provider.
        edge = ATLAS.connect_capability(
            consumer_id=self.provider.id,
            provider_id=cap.provider_id,
            contract_id=contract,
            transport="mcp",
        )
        try:
            timeout = timedelta(seconds=75)
            async with streamablehttp_client(
                edge.endpoint, timeout=timeout, sse_read_timeout=timeout
            ) as (read, write, _):
                async with ClientSession(
                    read, write, read_timeout_seconds=timeout
                ) as session:
                    await session.initialize()
                    reply = await session.call_tool(method, arguments)
            if reply.isError:
                raise RuntimeError(f"{contract}: MCP transport or handler error")
            response = reply.structuredContent
            if response is None:
                response = json.loads(
                    "".join(
                        item.text for item in reply.content if hasattr(item, "text")
                    )
                )
            if not response["ok"]:
                # Preserve machine-readable semantic codes across service hops.
                raise ValueError(response["message"])
            return (
                json.loads(response["result_json"])
                if "result_json" in response
                else response
            )
        finally:
            edge.close()

    def call(self, group, method, **arguments):
        return asyncio.run(self._call(group, method, arguments))

    def exchange(self, group, method, payload):
        return self.call(group, method, request_json=dumps(payload))


async def respond(response_type, fn, *args):
    try:
        result = await asyncio.to_thread(fn, *args)
        return response_type(ok=True, message="", result_json=dumps(result))
    except Exception as exc:
        return response_type(ok=False, message=str(exc), result_json="{}")
