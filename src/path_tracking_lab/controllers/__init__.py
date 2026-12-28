from path_tracking_lab.controllers.base import Controller
from path_tracking_lab.controllers.pure_pursuit import PurePursuit

CONTROLLERS: dict[str, type[Controller]] = {cls.name: cls for cls in (PurePursuit,)}
