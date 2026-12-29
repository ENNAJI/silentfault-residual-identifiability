"""Scénarios de sûreté et couverture des fautes pour WP6."""
from dataclasses import dataclass, asdict


@dataclass(frozen=True)
class SafetyScenario:
    name: str
    faults: tuple
    profile: str
    wind: str
    expected: str


SCENARIOS = (
    SafetyScenario('A3_gnss_loss', ('A3', 'GNSS_DROPOUT'), 'cruise', 'moderate', 'contained'),
    SafetyScenario('A1_can_delay', ('A1', 'CAN_DELAY'), 'turn', 'gusts', 'failover'),
    SafetyScenario('jam_gust', ('ELEVON_LEFT_JAM',), 'doublet', 'gusts', 'detect_reallocate'),
    SafetyScenario('motor_pitot', ('MOTOR_OFF', 'PITOT_BIAS'), 'climb', 'moderate', 'glide'),
    SafetyScenario('agent_reconfiguration', ('A5', 'RECONFIG_DELAY'), 'turn', 'moderate', 'contained'),
    SafetyScenario('double_fault_declared', ('A3', 'A1'), 'cruise', 'none', 'declare_unavailable'),
)


def coverage():
    return [asdict(s) for s in SCENARIOS]


def run_scenario(simulator, scenario, seeds=(1, 2, 3)):
    """Run a scenario without hiding an expected unsafe/unavailable result."""
    rows = []
    for seed in seeds:
        rows.append(simulator(scenario, seed))
    return {'scenario': scenario.name, 'expected': scenario.expected, 'n': len(rows), 'results': rows}
