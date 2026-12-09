"""
backend.py

The one place that talks to a model: a LiteLLM completion, run by llm_server.
Moved unchanged from runtime/llm.py (now in amiga_bt_replanning), which is now
a client of llm_server.

LiteLLM is used so the same call works against a local vLLM/ollama endpoint or
a cloud provider just by changing settings.

Defaults come from env vars (AGENT_* preferred; the LOCAL_*/MODEL_* names the
run scripts and the research harness already export are honoured as
fallbacks). llm_server takes each one as a ROS parameter and falls back to
these:
    AGENT_MODEL / LOCAL_MODEL             e.g. hosted_vllm/openai/gpt-oss-20b, gpt-5.6-sol
    AGENT_API_BASE / LOCAL_API_BASE       "" = the provider's official endpoint
    AGENT_TEMPERATURE / MODEL_TEMPERATURE
    AGENT_MAX_TOKENS / MODEL_MAX_TOKENS
    ENV_FILE_PATH                         .env holding provider API keys

The default MAX_TOKENS is sized for short replies. A caller that expects a
whole document (the mission planner returns a full XML plan) must pass
max_tokens explicitly: a silent cap truncates the reply mid-document.

litellm and python-dotenv are imported lazily, inside complete(), so importing
this module (and the client, which reads the defaults) needs neither.
"""

import os
import time
from typing import Optional

ENV_FILE_PATH = os.environ.get("ENV_FILE_PATH", "/amiga-ros2-bridge/.env")

_litellm = None


def _load():
    """Import and configure litellm once, on first use."""
    global _litellm
    if _litellm is None:
        import litellm
        from dotenv import load_dotenv

        # Let LiteLLM silently drop params a given provider doesn't support, so
        # the same call works across local and cloud models.
        litellm.drop_params = True
        load_dotenv(ENV_FILE_PATH)
        _litellm = litellm
    return _litellm


def _env(*names: str, default: str = "") -> str:
    """First non-empty value among `names`, else `default`."""
    for name in names:
        value = os.environ.get(name)
        if value:
            return value
    return default


MODEL = _env("AGENT_MODEL", "LOCAL_MODEL", default="hosted_vllm/openai/gpt-oss-120b")
API_BASE = _env("AGENT_API_BASE", "LOCAL_API_BASE", default="http://localhost:8000/v1")
OPENAI_API_KEY = _env("OPENAI_API_KEY", "LOCAL_OPENAI_API_KEY", default="dummy")
TEMPERATURE = float(_env("AGENT_TEMPERATURE", "MODEL_TEMPERATURE", default="0.2"))
MAX_TOKENS = int(_env("AGENT_MAX_TOKENS", "MODEL_MAX_TOKENS", default="2048"))

MAX_RATE_LIMIT_RETRIES = 3
RATE_LIMIT_BACKOFF_SEC = 1.0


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

    Retries a bounded number of times on rate limits; any other provider error
    propagates to the caller.
    """
    litellm = _load()
    messages = [
        {"role": "system", "content": system},
        {"role": "user", "content": user},
    ]
    base = API_BASE if api_base is None else api_base

    last_exc: Optional[Exception] = None
    for attempt in range(MAX_RATE_LIMIT_RETRIES):
        try:
            response = litellm.completion(
                model=model or MODEL,
                messages=messages,
                temperature=TEMPERATURE if temperature is None else temperature,
                max_tokens=MAX_TOKENS if max_tokens is None else max_tokens,
                api_key=OPENAI_API_KEY or None,
                api_base=base or None,
            )
            # Some providers return a None content on an empty/filtered reply
            return (response.choices[0].message.content or "").strip()
        except litellm.exceptions.RateLimitError as exc:
            last_exc = exc
            time.sleep(RATE_LIMIT_BACKOFF_SEC * (attempt + 1))

    raise RuntimeError(
        f"rate limited by {model or MODEL} after {MAX_RATE_LIMIT_RETRIES} attempts"
    ) from last_exc
