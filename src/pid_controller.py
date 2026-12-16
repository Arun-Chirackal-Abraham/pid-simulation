class PIDController:
    def __init__(
        self, kp, ki, kd, u_min=-float("inf"), u_max=float("inf"), antiwindup=False, N=None
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_memory = 0
        self.previous_measurement = None
        self.u_min = u_min
        self.u_max = u_max
        self.antiwindup = antiwindup
        self.N=N  # derivative filter coefficient
        self.filter_memory=0

    def pid_calc(self, set_point, measurement, dt):

        new_integral_memory = self.integral_memory
        error = set_point - measurement

        if self.previous_measurement is None:
            self.previous_measurement = measurement

        if self.N is not None:
            t_f=1/self.N     # t_f is the filter's time constant
            alpha=(self.N*dt)/(1+(self.N*dt))
        else:
            alpha=1


        # Proportional action
        proportional_action = self.kp * error

        # I_action: adds the errors with time to avoid offset
        new_integral_memory = (self.integral_memory) + error * dt


        measurement_change = measurement - self.previous_measurement    # D_Action: to prevent the oscillations
        self.previous_measurement = measurement    # D action is actually D= Kd*(de/dt) but this can cause sudden jerks in the begining of the resposne which causes physical issue
        integral_action = self.ki * new_integral_memory       # To avoid that we use the measurement change, so D = - Kd*(dy/dt)
        derivative_action = -(self.kd * measurement_change) / dt


        # Filter:
        d_f=(1-alpha)*self.filter_memory+(alpha)*derivative_action

        # PID Control Action
        u = proportional_action + integral_action + d_f
        self.filter_memory=d_f

        if u >= self.u_max:    #clipping
            u = self.u_max
        elif u <= self.u_min:
            u = self.u_min

    

        if (self.antiwindup and (u>=self.u_max and error>0)) or (self.antiwindup and (u<=self.u_min and error<0)) :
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
    print("After adding the derivative filter:")
    print("expected 0, 3.33, 2.22, 1.48 (α = 1/3)")
    pid5 = PIDController(kp=0, ki=0, kd=1, N=5)
    for y in [0, -1, -1, -1]:
        print(pid5.pid_calc(0, y, 0.1))
    print("Checking filters response to steady and fast signals")
    alpha = 0.5
    pid6 = PIDController(kp=0, ki=0, kd=1, N=10)
    for k in range(7):
        y = -0.1* k                      
        out = pid6.pid_calc(0, y, 0.1)
        expected = 1 - (1 - alpha) ** k
        print(k, out, expected)
    pid7 =PIDController(kp=1,ki=1,kd=0,u_min=0,u_max=5,antiwindup=True)
    pid7.integral_memory=20
    print("Clamoing issue before resolved: # expected 19.9 for the intergra memory(unwinds; old code gave 20)")
    print(pid7.pid_calc(10,11,0.1))
    print(pid7.integral_memory)
    
    