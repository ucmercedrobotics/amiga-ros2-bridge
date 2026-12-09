"""
client.py

Blocking client for llm_server's LlmAsk service.

ask() can be called from anywhere, including from inside another node's
callback: the request is sent and answered on a private node with its own
executor, spinning in a background thread, so the caller's executor is never
needed to complete the call.

The private node takes the process's --ros-args remaps and namespace, so a
node launched under a robot's namespace with /llm/ask remapped calls that
robot's own server. It does not take a `__node:=` rename (launch passes one
for `name=`), which would give it the caller's node name.

Env vars:
    AGENT_LLM_SERVICE           service to call (default /llm/ask)
    AGENT_LLM_SERVICE_WAIT_SEC  how long to wait for the service to appear
                                before giving up (default 30)
    AGENT_LLM_TIMEOUT_SEC       how long to wait for an answer; unset or <= 0
                                waits forever, as a direct LiteLLM call did
"""

import os
import sys
import threading
from typing import List, Optional, Tuple

DEFAULT_SERVICE = os.environ.get("AGENT_LLM_SERVICE", "/llm/ask")
SERVICE_WAIT_SEC = float(os.environ.get("AGENT_LLM_SERVICE_WAIT_SEC", "30"))
_timeout = float(os.environ.get("AGENT_LLM_TIMEOUT_SEC", "0") or 0)
CALL_TIMEOUT_SEC: Optional[float] = _timeout if _timeout > 0 else None

# --ros-args flags that take a value, and which of them the private node keeps.
_VALUE_FLAGS = {
    "-r",
    "--remap",
    "-p",
    "--param",
    "--params-file",
    "--log-level",
    "-e",
    "--enclave",
}
_REMAP_FLAGS = {"-r", "--remap"}


def ros_remap_args(argv: List[str]) -> List[str]:
    """The remap rules in `argv`'s --ros-args sections, minus node renames.

    Returns a list ready for Node(cli_args=...): ["--ros-args", "-r", rule, ...],
    or [] when there is nothing to keep.
    """
    kept: List[str] = []
    in_ros = False
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == "--ros-args":
            in_ros = True
        elif arg == "--":
            in_ros = False
        elif in_ros and arg in _VALUE_FLAGS and i + 1 < len(argv):
            value = argv[i + 1]
            i += 1
            if arg in _REMAP_FLAGS:
                lhs = value.split(":=", 1)[0]
                if lhs.rsplit(":", 1)[-1] != "__node":
                    kept += ["-r", value]
        i += 1
    return ["--ros-args", *kept] if kept else []


class LlmClient:
    """One private node + executor per process, started on first use."""

    def __init__(self, service_name: str = DEFAULT_SERVICE):
        self._service_name = service_name
        self._lock = threading.Lock()
        self._node = None
        self._client = None
        self._srv_type = None

    def _start(self):
        with self._lock:
            if self._client is not None:
                return
            import rclpy
            from rclpy.executors import (
                ExternalShutdownException,
                SingleThreadedExecutor,
            )
            from rclpy.node import Node

            from amiga_llm_interfaces.srv import LlmAsk

            if not rclpy.ok():
                rclpy.init()
            node = Node(
                f"llm_client_{os.getpid()}",
                cli_args=ros_remap_args(sys.argv),
                use_global_arguments=False,
                start_parameter_services=False,
            )
            client = node.create_client(LlmAsk, self._service_name)
            executor = SingleThreadedExecutor()
            executor.add_node(node)

            def spin():
                try:
                    executor.spin()
                except ExternalShutdownException:
                    pass
                except Exception:  # noqa: BLE001 - context torn down at exit
                    pass

            threading.Thread(target=spin, name="llm_client", daemon=True).start()
            self._node, self._client, self._srv_type = node, client, LlmAsk

    def ask(
        self,
        system: str,
        user: str,
        *,
        model: Optional[str] = None,
        temperature: Optional[float] = None,
        max_tokens: Optional[int] = None,
        timeout: Optional[float] = CALL_TIMEOUT_SEC,
    ) -> Tuple[str, str]:
        """Return (answer, model that answered). Raises RuntimeError on failure."""
        self._start()
        if not self._client.wait_for_service(timeout_sec=SERVICE_WAIT_SEC):
            raise RuntimeError(
                f"no LLM service on {self._client.srv_name} after "
                f"{SERVICE_WAIT_SEC:.0f}s -- is llm_server running?"
            )
        request = self._srv_type.Request()
        request.system = system
        request.user = user
        request.model = model or ""
        request.temperature = -1.0 if temperature is None else float(temperature)
        request.max_tokens = 0 if max_tokens is None else int(max_tokens)

        done = threading.Event()
        future = self._client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            future.cancel()
            raise RuntimeError(
                f"no answer from {self._client.srv_name} within {timeout:.0f}s"
            )
        if future.exception() is not None:
            raise RuntimeError(f"LLM call failed: {future.exception()}")
        response = future.result()
        if not response.success:
            raise RuntimeError(f"LLM call failed ({response.model}): {response.error}")
        return response.answer, response.model


_default: Optional[LlmClient] = None
_default_lock = threading.Lock()


def default_client() -> LlmClient:
    global _default
    with _default_lock:
        if _default is None:
            _default = LlmClient()
        return _default
