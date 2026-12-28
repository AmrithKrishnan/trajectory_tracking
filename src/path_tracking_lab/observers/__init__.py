from path_tracking_lab.observers.base import Observer
from path_tracking_lab.observers.raw import RawMeasurements

OBSERVERS: dict[str, type[Observer]] = {cls.name: cls for cls in (RawMeasurements,)}
