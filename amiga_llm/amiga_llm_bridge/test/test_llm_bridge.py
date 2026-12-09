"""Unit tests for amiga_llm_bridge that need no model and no server."""

import threading
from types import SimpleNamespace

import pytest

from amiga_llm_bridge.client import ros_remap_args
from amiga_llm_bridge.llm_server import resolve_request

DEFAULTS = {"model": "default-model", "temperature": 0.2, "max_tokens": 2048}


def _req(model="", temperature=-1.0, max_tokens=0):
    return SimpleNamespace(model=model, temperature=temperature, max_tokens=max_tokens)


def test_sentinels_mean_server_defaults():
    assert resolve_request(_req(), DEFAULTS) == DEFAULTS


def test_explicit_values_win():
    got = resolve_request(_req("m", 0.0, 8192), DEFAULTS)
    assert got == {"model": "m", "temperature": 0.0, "max_tokens": 8192}


def test_remaps_and_namespace_kept_node_rename_dropped():
    argv = [
        "/x/triage",
        "--ros-args",
        "-r",
        "__node:=triage",
        "-r",
        "__ns:=/r1",
        "--params-file",
        "/tmp/p.yaml",
        "-p",
        "use_sim_time:=true",
        "-r",
        "/llm/ask:=llm/ask",
        "--remap",
        "triage:__node:=other",
        "--log-level",
        "info",
    ]
    assert ros_remap_args(argv) == [
        "--ros-args",
        "-r",
        "__ns:=/r1",
        "-r",
        "/llm/ask:=llm/ask",
    ]


def test_no_ros_args():
    assert ros_remap_args(["prog", "-r", "a:=b"]) == []


def test_round_trip_through_a_server(monkeypatch):
    """A real LlmAsk call through the client, with the model stubbed out."""
    rclpy = pytest.importorskip("rclpy")
    from rclpy.executors import MultiThreadedExecutor

    from amiga_llm_bridge import backend, client, llm_server

    seen = {}

    def fake_complete(system, user, **kwargs):
        seen.update(kwargs, system=system, user=user)
        return f"echo: {user}"

    monkeypatch.setattr(backend, "complete", fake_complete)
    if not rclpy.ok():
        rclpy.init()
    server = llm_server.LlmServer()
    executor = MultiThreadedExecutor()
    executor.add_node(server)
    t = threading.Thread(target=executor.spin, daemon=True)
    t.start()
    try:
        c = client.LlmClient()
        answer, model = c.ask("sys", "hello", max_tokens=99, timeout=10)
        assert answer == "echo: hello"
        assert model == server.get_parameter("model").value
        assert seen["max_tokens"] == 99 and seen["system"] == "sys"

        def boom(*_a, **_k):
            raise ValueError("provider down")

        monkeypatch.setattr(backend, "complete", boom)
        with pytest.raises(RuntimeError, match="provider down"):
            c.ask("sys", "hello", timeout=10)
    finally:
        executor.shutdown()
        server.destroy_node()
