class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_memory = 0
        self.derivative_memory = 0

    def pid_calc(self, set_point, measurement, dt):
        error = set_point - measurement

        # Proportional action
        proportional_action = self.kp * error

        # I_action: adds the errors with time to avoid offset
        self.integral_memory += error * dt

        # D_Action: to prevent the oscillations
        derivative_error = error - self.derivative_memory
        self.derivative_memory = error
        integral_action = self.ki * self.integral_memory
        derivative_action = (self.kd * derivative_error) / dt

        # PID Control Action
        pid_action = proportional_action + integral_action + derivative_action

        return pid_action

if __name__=="__main__":
    pid = PIDController(2.0, 0.5, 0.1)
    print(pid.pid_calc(30, 25, 0.1))  # expected 15.25
    print(pid.pid_calc(30, 27, 0.1))  # expected 4.4
    print(pid.pid_calc(30, 29, 0.1))  # expected 0.45
 