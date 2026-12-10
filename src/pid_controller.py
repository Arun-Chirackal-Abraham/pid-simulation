class PIDController:
    def __init__(
        self, kp, ki, kd, u_min=-float("inf"), u_max=float("inf"), antiwindup=False
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_memory = 0
        self.previous_measurement = None
        self.u_min = u_min
        self.u_max = u_max
        self.antiwindup = antiwindup

    def pid_calc(self, set_point, measurement, dt):

        new_integral_memory = self.integral_memory
        error = set_point - measurement

        if self.previous_measurement is None:
            self.previous_measurement = measurement

        # Proportional action
        proportional_action = self.kp * error

        # I_action: adds the errors with time to avoid offset
        new_integral_memory = (self.integral_memory) + error * dt

        # D_Action: to prevent the oscillations
        # D action is actually D= Kd*(de/dt) but this can cause sudden jerks in the begining of the resposne which causes physical issue
        # To avoid that we use the measurement change, so D = - Kd*(dy/dt)
        measurement_change = measurement - self.previous_measurement
        self.previous_measurement = measurement
        integral_action = self.ki * new_integral_memory
        derivative_action = -(self.kd * measurement_change) / dt

        # PID Control Action
        u = proportional_action + integral_action + derivative_action

        saturation = False
        if u >= self.u_max:
            u = self.u_max
            saturation = True

        elif u <= self.u_min:
            u = self.u_min
            saturation = True

        if self.antiwindup and saturation:
            pass
        else:
            self.integral_memory = new_integral_memory

        return u


if __name__ == "__main__":

    pid1 = PIDController(2.0, 0.5, 0.1)
    pid2 = PIDController(2.0, 0.5, 0.1, u_max=5)
    print(pid1.pid_calc(30, 25, 0.1))  # expected 10.25
    print(pid1.pid_calc(30, 27, 0.1))  # expected 4.4
    print(pid1.pid_calc(30, 29, 0.1))  # expected 0.45
    print(pid2.pid_calc(30, 25, 0.1))  # expected 5
    pid3 = PIDController(2.0, 1.0, 0.0, u_max=5, antiwindup=True)
    pid4 = PIDController(2.0, 1.0, 0.0, u_max=5)
    print("After clamping")
    for _ in range(4):
        pid3.pid_calc(30, 0, 0.1)
        pid4.pid_calc(30, 0, 0.1)
    print(pid3.integral_memory)  # expected 0  (frozen)
    print(pid4.integral_memory)
