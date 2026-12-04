class Plant:
    def __init__(self, tau, K):
        self.tau = tau  # Tau = RC, R = Resistance, C = Capacitance
        self.K = K  # K= Steady State Gain
        self.y = 0

    def temp_calc(self, u, dt):
        change_in_y = (((self.K * u - self.y) / self.tau)) * dt
        self.y = self.y + change_in_y
        return self.y


if __name__ == "__main__":
    plant1 = Plant(5, 2)
    for i in range(500):
        temp = plant1.temp_calc(1, 0.1)
        if i == 49:
            print("After 5 seconds: ", temp)
    print("After 50 seconds :", temp)
