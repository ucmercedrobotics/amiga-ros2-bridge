"""
llm.py

The agents' single entry point to a model. A client of llm_server
(amiga_llm_bridge): complete() sends an LlmAsk request and blocks for the
answer. Model selection, the endpoint, LiteLLM and its rate-limit retry all
live in the server now; agents call complete() and never touch either.

complete() is safe to call from inside a node callback: the request goes out
on the client's own node and executor (amiga_llm_bridge.client).

MODEL names the model for policy.label(). It starts as the env default the
server would use (AGENT_MODEL / LOCAL_MODEL) and is updated to the model the
server reports on every answer, so a label written after a call names the
model that actually answered.

Note the server's default max tokens is sized for short replies. Agents that
emit a whole document (the mission planner returns a full XML plan) must pass
max_tokens explicitly: a silent cap truncates the reply mid-document.
"""

from typing import Optional

from amiga_llm_bridge import backend
from amiga_llm_bridge.client import default_client

MODEL = backend.MODEL


def complete(
    system: str,
    user: str,
    *,
    model: Optional[str] = None,
    api_base: Optional[str] = None,
    temperature: Optional[float] = None,
    max_tokens: Optional[int] = None,
) -> str:
    """One system+user completion. Returns the assistant text (never None).

    Raises RuntimeError when the server reports a provider error or cannot be
    reached. api_base is a server setting (llm_server's api_base parameter);
    passing one here is an error.
    """
    global MODEL
    if api_base is not None:
        raise ValueError("api_base is set on llm_server, not per call")
    answer, answered_by = default_client().ask(
        system,
        user,
        model=model,
        temperature=temperature,
        max_tokens=max_tokens,
    )
    if answered_by:
        MODEL = answered_by
    return answer


def strip_code_fence(text: str) -> str:
    """Remove a leading/trailing markdown code fence if the model added one."""
    text = text.strip()
    if text.startswith("```"):
        lines = text.splitlines()
        lines = lines[1:]  # drop opening ``` or ```promela
        if lines and lines[-1].strip() == "```":
            lines = lines[:-1]
        text = "\n".join(lines).strip()
    return text
