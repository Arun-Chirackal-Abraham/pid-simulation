class PIDController:
    def __init__(self, kp, ki, kd, u_min=-float("inf"), u_max=float("inf")):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_memory = 0
        self.previous_measurement = None
        self.u_min = u_min
        self.u_max = u_max

    def pid_calc(self, set_point, measurement, dt):
        error = set_point - measurement
        if self.previous_measurement is None:
            self.previous_measurement = measurement

        # Proportional action
        proportional_action = self.kp * error

        # I_action: adds the errors with time to avoid offset
        self.integral_memory += error * dt

        # D_Action: to prevent the oscillations
        # D action is actually D= Kd*(de/dt) but this can cause sudden jerks in the begining of the resposne which causes physical issue
        # To avoid that we use the measurement change, so D = - Kd*(dy/dt)
        measurement_change = measurement - self.previous_measurement
        self.previous_measurement = measurement
        integral_action = self.ki * self.integral_memory
        derivative_action = -(self.kd * measurement_change) / dt

        # PID Control Action
        pid_action = proportional_action + integral_action + derivative_action
        if pid_action >= self.u_max:
            pid_action = self.u_max
        elif pid_action <= self.u_min:
            pid_action = self.u_min

        return pid_action


if __name__ == "__main__":
    pid1 = PIDController(2.0, 0.5, 0.1)
    pid2 = PIDController(2.0, 0.5, 0.1,u_max=5)
    print(pid1.pid_calc(30, 25, 0.1))  # expected 10.25
    print(pid1.pid_calc(30, 27, 0.1))  # expected 4.4
    print(pid1.pid_calc(30, 29, 0.1))  # expected 0.45
    print(pid2.pid_calc(30, 25, 0.1))  # expected 5
