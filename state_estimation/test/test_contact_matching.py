"""Verify that the live estimator uses the contact phase at the IMU stamp."""

from collections import deque
from types import SimpleNamespace

from rclpy.logging import get_logger

from state_estimation.state_estimation_node import StateEstimationNode


def test_contact_matching_uses_causal_fresh_records() -> None:
    """A future contact must neither replace nor refresh the causal record."""
    node = SimpleNamespace(
        _StateEstimationNode__contact_history = [
            deque( [ ( 9.995, False ), ( 10.020, True ) ] ),
            deque( [ ( 9.995, True ) ] ),
            deque( [ ( 9.995, False ) ] ),
            deque( [ ( 9.995, True ) ] ),
        ],
        _StateEstimationNode__foot_force_timeout = 0.05,
        _StateEstimationNode__assume_stance_without_force = False,
        get_logger = lambda: get_logger( "test_contact_matching" ),
    )

    contact = StateEstimationNode._StateEstimationNode__get_contact_flags( node, 10.000 )
    assert contact.tolist() == [ False, True, False, True ]

    contact = StateEstimationNode._StateEstimationNode__get_contact_flags( node, 10.020 )
    assert contact.tolist() == [ True, True, False, True ]

    assert StateEstimationNode._StateEstimationNode__get_contact_flags( node, 9.990 ) is None
    node._StateEstimationNode__assume_stance_without_force = True
    contact = StateEstimationNode._StateEstimationNode__get_contact_flags( node, 10.060 )
    assert contact.tolist() == [ True, True, True, True ]
