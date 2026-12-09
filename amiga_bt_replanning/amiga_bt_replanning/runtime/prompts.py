"""
prompts.py

Single Jinja2 entry point shared by every agent.

Prompts live as `.j2` templates under `prompts/<agent>/`, installed into the
owning package's share directory. Agents call render() and never build prompt
strings by hand — that keeps prompt tuning out of the Python and lets each agent
inject its own runtime context (AP vocabularies, world state, failure events).

render() here reads this package's templates (mission_planner/, arbiter/). A
package with its own agents makes its own renderer with renderer_for(package).

Env vars:
    AGENT_PROMPT_DIR    override the template root: one directory, or several
                        separated by os.pathsep. Point it at a source tree's
                        `prompts/` to iterate on prompts without rebuilding.
                        Searched before the package's installed templates.
"""

import os
from typing import Callable

from ament_index_python.packages import get_package_share_directory
from jinja2 import ChoiceLoader, Environment, FileSystemLoader, StrictUndefined


def _override_dirs():
    raw = os.environ.get("AGENT_PROMPT_DIR") or ""
    return [d for d in raw.split(os.pathsep) if d]


def renderer_for(package: str) -> Callable[..., str]:
    """A render(name, **variables) for templates installed by `package`."""
    roots = _override_dirs() + [
        os.path.join(get_package_share_directory(package), "prompts")
    ]
    env = Environment(
        loader=ChoiceLoader([FileSystemLoader(root) for root in roots]),
        # A mistyped variable must fail loudly. The default (Undefined) renders
        # it as an empty string, which silently drops part of a system prompt.
        undefined=StrictUndefined,
        trim_blocks=True,
        lstrip_blocks=True,
    )

    def render(name: str, **variables) -> str:
        """Render a template by path relative to the prompt root.

        >>> render("arbiter/viability_system.j2", ...)
        """
        return env.get_template(name).render(**variables).strip()

    return render


render = renderer_for("amiga_bt_replanning")
