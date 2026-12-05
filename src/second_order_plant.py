class Second_Order_Plant:
    def __init__(self, K, omega, zeta, x1=0, x2=0):
        self.K = K
        self.omega = omega
        self.zeta = zeta
        self.x1 = x1
        self.x2 = x2

    def step(self, u, dt):
        dx1 = self.x2 * dt
        dx2 = (
            (self.K * (self.omega**2) * u)
            - (2 * self.zeta * self.x2 * self.omega)
            - ((self.omega**2) * self.x1)
        ) * dt
        self.x1 += dx1
        self.x2 += dx2
        return self.x1


if __name__ == "__main__":
    demo_plant1 = Second_Order_Plant(0.25, 2, 0.2)
    t = 100
    dt = 0.1
    steps = int(t / dt)
    for each_Step in range(steps):
        r = demo_plant1.step(1, dt)
        if each_Step == 499:
            print("Response at time instant 50s is", r)

    print("Response after 100s is ", r)
