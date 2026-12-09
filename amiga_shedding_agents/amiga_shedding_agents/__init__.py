"""The task-shedding agents: where a robot's replanning stack meets the fleet.

Triage, note interpretation and the mission bridge, flat in this package. They
run beside the replanning loop from ``amiga_bt_replanning`` (planner, arbiter,
world state) and import its libraries -- the mission vocabulary, ontology and
task records, the model client, prompts and status -- never the other way round.
"""
