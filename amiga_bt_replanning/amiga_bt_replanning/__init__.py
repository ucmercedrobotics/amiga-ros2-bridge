"""Replanning for the Amiga's behaviour tree, and the libraries it decides with.

One package, three directories, and the split between them is what each part is
allowed to know:

    runtime/        how an agent is wired -- model, prompts, status, spin
    mission/        the plan document: its schema, vocabulary and tasks
    replanning/     the self-correction loop: planner, arbiter, world state

The dependency direction is downward through that list and never back up, with
one named exception: ``mission/vocabulary.py`` is pure data that imports nothing
from this package, so any layer may use it. ``mission`` holds no rclpy at all --
it is a library, unit-testable with no ROS and no network. When something needs
to reach sideways -- the arbiter needs the ontology -- it imports the library,
never the other agent, because agents coordinate over topics and services.

``test/test_layering.py`` enforces those rules. They are the kind that decay
silently, and a layout nobody checks is a layout that stops being true.

Packages that add agents of their own (fleet coordination, for one) import from
here; nothing here imports from them.
"""
