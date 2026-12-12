from raphael_fleet_supervisor.policy import BatteryDecision as Decision, BatteryPolicy


def test_dock_threshold_charge_confirmation_and_resume():
    policy = BatteryPolicy()
    assert policy.observe(0, 0.2, -1.0, False) == Decision.SURVEY
    assert policy.observe(1, 0.19, -1.0, False) == Decision.DOCK
    assert policy.observe(2, 0.21, -1.0, False) == Decision.DOCK
    assert policy.observe(3, 0.21, 0.0, True) == Decision.HOLD
    assert policy.observe(4, 0.22, 0.3, True) == Decision.HOLD
    assert policy.observe(7, 0.90, 0.3, True) == Decision.CHARGE
    assert policy.observe(8, 0.91, 0.0, True) == Decision.RESUME
    assert policy.observe(9, 0.91, 0.0, False) == Decision.DOCK
    policy.acknowledge_undock()
    assert policy.observe(10, 0.91, 0.0, False) == Decision.SURVEY


def test_missing_dock_or_invalid_soc_clears_charge_evidence():
    policy = BatteryPolicy()
    policy.observe(0, 0.15, 0.5, True)
    assert policy.observe(3, 0.4, 0.5, True) == Decision.CHARGE
    assert policy.observe(4, float('nan'), 0.5, True) == Decision.HOLD
    assert policy.observe(5, 0.92, 0.0, None) == Decision.HOLD
    assert policy.observe(6, 0.92, 0.0, True) == Decision.HOLD
