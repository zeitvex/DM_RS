from dataclasses import dataclass

@dataclass
class MotorState:
    position: float = 0.0
    velocity: float = 0.0
    torque: float = 0.0
    temperature: float = 0.0

class RobStrideMotor:
    def __init__(self, name: str, motor_id: int, model: str):
        """
        初始化电机对象。
        
        :param name: 电机名称 (例如 "knee")
        :param motor_id: 电机 ID
        :param model: 电机型号 (例如 "rs-06")
        """
        self.name = name
        self.id = motor_id
        self.model = model
        self.state = MotorState()
        
    def update_state(self, pos: float, vel: float, torque: float, temp: float):
        """
        更新电机状态。
        """
        self.state.position = pos
        self.state.velocity = vel
        self.state.torque = torque
        self.state.temperature = temp
