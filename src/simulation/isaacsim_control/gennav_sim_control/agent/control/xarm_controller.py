
class BaseXarmController:
    """Convert eef pose to joint position
    """
    def __init__(self) -> None:
        pass


class SimXarmController(BaseXarmController):
    def __init__(self) -> None:
        pass
    def set_pos(self, pos):
        pass
    def set_vel(self, vel):
        pass
    def set_joint(self, joint):
        pass
    def get_joint(self):
        pass
    def get_pos(self):
        pass

class RealXarmController(BaseXarmController):
    def __init__(self) -> None:
        pass
    def set_pos(self, pos):
        pass
    def set_vel(self, vel):
        pass
    def set_joint(self, joint):
        pass
    def get_joint(self):
        pass
    def get_pos(self):
        pass

