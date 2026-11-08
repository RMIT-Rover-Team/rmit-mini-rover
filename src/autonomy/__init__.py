"""Autonomy for the RMIT mini rover: find people, face them and follow them.

Runs on the laptop next to the object detector; drives the rover by sending
the same DATA packets as the controller. See README.md.
"""
from .follower import (ACQUIRE, LOST, NO_VISION, SEARCH, TRACK, Command, Detection, DetectionResult,
                       FollowConfig, PersonFollower)
from .rover import body_motion, mix, mix_packet

__all__ = ["ACQUIRE", "LOST", "NO_VISION", "SEARCH", "TRACK", "Command", "Detection", "DetectionResult",
           "FollowConfig", "PersonFollower", "body_motion", "mix", "mix_packet"]
