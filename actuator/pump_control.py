from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


def pump_on() -> None:
    """Start the ground-based spray pump. Placeholder until pump wiring is finalized."""
    logger.info("[PLACEHOLDER] pump_on()")


def pump_off() -> None:
    """Stop the ground-based spray pump. Placeholder until pump wiring is finalized."""
    logger.info("[PLACEHOLDER] pump_off()")


def spray_reaction_compensate() -> tuple[float, float, float]:
    """Return an ENU feedforward (vx, vy, vz) correction for spray reaction force.

    Placeholder: returns zero until the reaction-force model is measured.
    """
    logger.info("[PLACEHOLDER] spray_reaction_compensate()")
    return (0.0, 0.0, 0.0)
