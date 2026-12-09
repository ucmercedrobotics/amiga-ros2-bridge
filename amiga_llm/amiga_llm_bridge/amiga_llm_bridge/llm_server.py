"""
llm_server.py

Serves LlmAsk: one system+user completion through backend.complete (LiteLLM).
Every node that needs a model calls this service, through client.py, instead
of LiteLLM directly, so the model is configured, swapped and logged in one
place.

Parameters (each defaults to the env var backend.py reads, so existing run
scripts behave the same):
    service_name   default /llm/ask
    model          AGENT_MODEL / LOCAL_MODEL
    api_base       AGENT_API_BASE / LOCAL_API_BASE ("" = provider's endpoint)
    temperature    AGENT_TEMPERATURE / MODEL_TEMPERATURE
    max_tokens     AGENT_MAX_TOKENS / MODEL_MAX_TOKENS
"""

import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from amiga_llm_interfaces.srv import LlmAsk

from . import backend


def resolve_request(request, defaults: dict) -> dict:
    """Map LlmAsk's "use the default" sentinels onto concrete call arguments."""
    return {
        "model": request.model or defaults["model"],
        "temperature": (
            defaults["temperature"] if request.temperature < 0 else request.temperature
        ),
        "max_tokens": (
            defaults["max_tokens"] if request.max_tokens <= 0 else request.max_tokens
        ),
    }


class LlmServer(Node):
    def __init__(self):
        super().__init__("llm_server")

        self.declare_parameter("service_name", "/llm/ask")
        self.declare_parameter("model", backend.MODEL)
        self.declare_parameter("api_base", backend.API_BASE)
        self.declare_parameter("temperature", backend.TEMPERATURE)
        self.declare_parameter("max_tokens", backend.MAX_TOKENS)

        self._service_name = self.get_parameter("service_name").value
        self._defaults = {
            "model": self.get_parameter("model").value,
            "temperature": float(self.get_parameter("temperature").value),
            "max_tokens": int(self.get_parameter("max_tokens").value),
        }
        self._api_base = self.get_parameter("api_base").value

        # Reentrant, with a MultiThreadedExecutor in main(): a completion
        # blocks for seconds, and the agents on one robot must not queue
        # behind each other's calls.
        self.create_service(
            LlmAsk,
            self._service_name,
            self._on_ask,
            callback_group=ReentrantCallbackGroup(),
        )

        self.get_logger().info(
            f"service={self._service_name} model={self._defaults['model']} "
            f"api_base={self._api_base or '(provider default)'} "
            f"temperature={self._defaults['temperature']} "
            f"max_tokens={self._defaults['max_tokens']}"
        )

    def _on_ask(self, request, response):
        args = resolve_request(request, self._defaults)
        response.model = args["model"]
        t0 = time.monotonic()
        try:
            response.answer = backend.complete(
                request.system,
                request.user,
                api_base=self._api_base,
                **args,
            )
            response.success = True
            response.error = ""
        except Exception as exc:  # noqa: BLE001 - reported to the caller
            response.success = False
            response.answer = ""
            response.error = f"{type(exc).__name__}: {exc}"
            self.get_logger().warn(f"completion failed: {response.error}")
        self.get_logger().debug(
            f"{args['model']} answered in {time.monotonic() - t0:.2f}s "
            f"(success={response.success})"
        )
        return response


def main() -> None:
    """Spin until asked to stop, then clean up without a traceback."""
    rclpy.init()
    node = LlmServer()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
