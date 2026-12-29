"""All controllers by name. Add a class here and it appears in the user interface."""

from path_tracking_lab.controllers.base import Controller
from path_tracking_lab.controllers.classical import PID, Cascade
from path_tracking_lab.controllers.guidance import IntegralLineOfSight, LineOfSight, Stanley, VectorField
from path_tracking_lab.controllers.hybrid import PursuitInnerLQI, PursuitPlusLQR
from path_tracking_lab.controllers.nonlinear import Backstepping, FeedbackLinearisation, SlidingMode, SuperTwisting
from path_tracking_lab.controllers.pure_pursuit import (
    AdaptivePurePursuit,
    FeedforwardPurePursuit,
    IntegralPurePursuit,
    PurePursuit,
    RegulatedPurePursuit,
)
from path_tracking_lab.controllers.state_feedback import LQI, LQR, LQRFeedforward, PolePlacement, PreviewLQR

CONTROLLERS: dict[str, type[Controller]] = {
    cls.name: cls
    for cls in (
        PurePursuit, AdaptivePurePursuit, IntegralPurePursuit, FeedforwardPurePursuit, RegulatedPurePursuit,
        Stanley, LineOfSight, IntegralLineOfSight, VectorField,
        PID, Cascade, PolePlacement, FeedbackLinearisation, Backstepping, SlidingMode, SuperTwisting,
        LQR, LQRFeedforward, LQI, PreviewLQR,
        PursuitInnerLQI, PursuitPlusLQR,
    )
}  # fmt: skip
