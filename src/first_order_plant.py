class First_Order_Plant:
    def __init__(self, tau, K, y0=0):
        self.tau = tau  # Time constant, Tau = R*C
        self.K = K  # Steady State Gain, K = R
        self.y = y0  # initial temperature of the Room

    def step(self, u, dt):
        # calculating dy/dt = (K·u − y) / τ
        change_in_y = (((self.K * u - self.y) / self.tau)) * dt

        # calculating new temperature
        self.y = self.y + change_in_y
        return self.y


if __name__ == "__main__":
    plant1 = First_Order_Plant(5, 2)
    for i in range(500):
        temp = plant1.step(1, 0.1)
        if i == 49:
            print("After 5 seconds: ", temp)
    print("After 50 seconds :", temp)
