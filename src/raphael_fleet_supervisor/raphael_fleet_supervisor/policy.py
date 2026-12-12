"""Deterministic battery policy. BatteryState percentage uses the interval [0, 1]."""

from enum import Enum
from math import isfinite


class BatteryDecision(str, Enum):
    HOLD = 'hold'
    SURVEY = 'survey'
    DOCK = 'dock'
    CHARGE = 'charge'
    RESUME = 'resume'


class BatteryPolicy:
    def __init__(self, low=0.20, high=0.90, min_charge_amp=0.1, charge_dwell_s=3.0):
        if not (isfinite(low) and isfinite(high) and 0 <= low < high <= 1):
            raise ValueError('battery thresholds must be ordered within [0, 1]')
        if not (isfinite(min_charge_amp) and min_charge_amp > 0):
            raise ValueError('charge current must be positive')
        if not (isfinite(charge_dwell_s) and charge_dwell_s > 0):
            raise ValueError('charge dwell must be positive')
        self.low = low
        self.high = high
        self.min_charge_amp = min_charge_amp
        self.charge_dwell_s = charge_dwell_s
        self.dock_requested = False
        self.charging_verified = False
        self.charge_started = None

    def observe(self, now, soc, current, docked):
        if not (isfinite(soc) and 0 <= soc <= 1) or docked is None:
            self.charge_started = None
            self.charging_verified = False
            return BatteryDecision.HOLD
        if soc < self.low:
            self.dock_requested = True

        if docked:
            self.dock_requested = True
            if isfinite(current) and current >= self.min_charge_amp:
                if self.charge_started is None:
                    self.charge_started = now
                if now - self.charge_started >= self.charge_dwell_s:
                    self.charging_verified = True
            elif not self.charging_verified:
                self.charge_started = None
            if self.charging_verified and soc > self.high:
                return BatteryDecision.RESUME
            return BatteryDecision.CHARGE if self.charging_verified else BatteryDecision.HOLD

        self.charge_started = None
        self.charging_verified = False
        if self.dock_requested:
            return BatteryDecision.DOCK
        return BatteryDecision.SURVEY

    def acknowledge_undock(self):
        """Clear the dock request after the executive verifies successful undocking."""
        self.dock_requested = False
        self.charging_verified = False
        self.charge_started = None
