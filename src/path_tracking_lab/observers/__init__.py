from path_tracking_lab.observers.base import Observer
from path_tracking_lab.observers.model_based import (
    ExtendedKalman,
    ExtendedKalmanBias,
    Kalman,
    KalmanBias,
    Luenberger,
    LuenbergerBias,
)
from path_tracking_lab.observers.raw import RawMeasurements

OBSERVERS: dict[str, type[Observer]] = {
    cls.name: cls
    for cls in (RawMeasurements, Luenberger, LuenbergerBias, Kalman, KalmanBias, ExtendedKalman, ExtendedKalmanBias)
}
