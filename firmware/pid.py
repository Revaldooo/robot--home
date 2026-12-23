class PIDController:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float = 10.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, setpoint: float, measured: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")
        error = setpoint - measured
        self.integral += error * dt
        # Anti-windup: clamp nilai integral dalam batas [-integral_limit, integral_limit]
        self.integral = max(-self.integral_limit, min(self.integral, self.integral_limit))
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        return (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0