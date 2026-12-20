# PID Control in Python – from simulation to identification and SIMC tuning

![tests](https://github.com/Arun-Chirackal-Abraham/pid-simulation/actions/workflows/tests.yml/badge.svg)

I have designed a discrete PID controller using Python from scratch. It has anti-windup, so the integral doesn't keep growing while the actuator is at its limit, and it also has a derivative noise filter.
This controller is tuned with SIMC from a first order plus dead time (FOPDT) model. The model was identified from noisy step data. The controller was also tested for load disturbance. I also checked it for ±30 % model errors. The same controller will run the motor speed loop on my Raspberry Pi test bench.

## Highlights
- **Anti-windup:** with an actuator limit, sign-aware clamping cuts the overshoot from 31.7 % to 1.1 %.
- **Noise filter:** a first-order filter on the derivative term reduces control chatter 18× while the overshoot stays almost the same.
- **System identification:** gain, dead time and time constant were estimated from a noisy step test (K = 2.00, θ = 1.09 s, τ = 4.85 s; true values 2, 1, 5).
- **SIMC tuning on the true plant:** 1.98 % overshoot and 4.1 s settling; a load disturbance causes a 12 % dip that is removed in 12.9 s.
- **Robustness:** stable for ±30 % errors in K, τ and θ; worst case 11.4 % overshoot.

![Main figure](images/simc_closed_loop_disturbance.png)

## Repository structure
```
pid-simulation/
├── src/
│   ├── pid_controller.py             # PID class: clipping, anti-windup, derivative filter
│   ├── first_order_plant.py            # first-order plant
│   ├── delayed_plant_first_order.py  # first-order plant with dead time (FOPDT)
│   └── second_order_plant.py         # second-order plant
├── notebook/
│   ├── 01_first_order_step_response.ipynb
│   ├── 02_second_order_step_response.ipynb
│   ├── 03_closed_loop_pid_simulation.ipynb   # P vs PI vs PID
│   ├── 04_antiwindup.ipynb                    # windup and clamping
│   ├── 05_noise_PI_Vs_PID.ipynb               # noise and derivative filter
│   └── 06_system_identification.ipynb         # step test, FOPDT fit, SIMC, robustness
├── tests/
│   ├── test_pid.py                   # unit tests for the controller
│   └── test_plants.py                # dead-time test for the delayed plant
├── data/                             # step test and closed-loop data (CSV)
├── images/                           # figures used in this README
├── .github/workflows/tests.yml       # runs pytest on every push (CI)
├── pytest.ini
└── requirements.txt
```

## Results
### P vs PI vs PID
A P controller is proportional to the error, so it needs a non-zero error to produce any control input. That is why it always leaves an offset. In our case the response settled at 16 instead of 20.

Adding integral action removes the offset. The integral keeps adding up the error until it holds the control input the plant needs at the setpoint. But it results in an overshoot (10.2 %), because the integral collects error during the rise.

Adding D made the overshoot worse (12.8 %). A first-order plant has no momentum to damp, so D only brakes the rise; the slower rise makes the integral collect even more, which increases the overshoot.

For a first-order plant, PI is therefore the right choice.

| Controller | Final value (setpoint 20) | Overshoot | Peak time |
|---|---|---|---|
| P | 16 (offset 4) | – | – |
| PI | 20 | 10.2 % | 4.04 s |
| PID | 20 | 12.8 % | 4.43 s |

![P vs PI vs PID](images/closed_loop_comparison.png)

### Windup and anti-windup
Real actuators have their own limits. Once the control input demands 100 % or more of the actuator limit, the actuator enters saturation. Even when the actuator is saturated, the integral keeps adding up the error (windup). So when the response finally reaches the setpoint, the oversized integral keeps the actuator at its limit, and as a result the response overshoots and settles slowly.

In this project I compared three cases: no limits, limits without anti-windup, and limits with clamping. Clamping freezes the integral while the actuator is saturated and the error would push it further into the limit. If the error has the opposite sign, the integral can still unwind. The windup raised the overshoot from 10.2 % to 31.7 %; clamping brought it down to 1.1 % and also gave a faster settling time (6.2 s).

| Case | Overshoot | Settling time |
|---|---|---|
| No limit | 10.2 % | 7.9 s |
| u_max = 15, no anti-windup | 31.7 % | 15.7 s |
| u_max = 15, with anti-windup | 1.1 % | 6.2 s |

![Windup comparison](images/windup_demo.jpg)

### Noise and the derivative filter
Real sensor signals contain noise, a fast random error on top of the true value. Noise is usually a high-frequency signal. The derivative term reacts to the change of the measurement between samples, divided by dt, so it strongly amplifies this fast noise. With an unfiltered PID the control input chatters: it jumps up and down every sample, which in a real system means current spikes in an electrical drive or vibration in a mechanical one.

I added a first-order low-pass filter on the derivative term. It lets the slow, real change pass through and removes most of the fast noise. The con of using the filter is lag: the filtered derivative only takes a part of each new value, so it needs a few samples to follow a real change. The parameter N sets this trade-off (smaller N = more filtering, more lag).

With N = 5, the chatter (std of u) dropped from 8.0 to 0.44, about 18× lower, while the overshoot barely changed (12.9 % to 12.4 %).

| Controller | Overshoot | Chatter (std of u) |
|---|---|---|
| PI | 10.26 % | 0.20 |
| PID, no filter | 12.90 % | 8.00 |
| PID, N = 100 | 12.79 % | 3.12 |
| PID, N = 20 | 12.73 % | 1.05 |
| PID, N = 5 | 12.43 % | 0.44 |

![PI vs PID vs filtered PID](images/filtered_responses.jpg)

![Controller output chatter](images/chatter_comparison.png)

### System identification and SIMC tuning
In a real plant the gain K, time constant τ and dead time θ are unknown, but SIMC needs exactly these three values to compute the gains. So I first identified them from an open-loop step test: a hidden plant (with dead time and sensor noise) was held at u = 0, then stepped to u = 5, and the noisy response was logged to CSV. From then on, only the CSV was used.

- **K:** change in y divided by change in u, using averages of the flat parts before and after the step (averaging removes the noise).
- **θ:** time from the step until y first exceeds the baseline + 3σ of the noise (noise std = 0.05, so 3σ = 0.15; noise alone rarely crosses it).
- **τ:** time to reach 63 % of the total change, counted from the start of the response (minus θ).

The threshold always detects the start slightly late, so θ is overestimated (+9 %) and τ, which subtracts θ, comes out slightly small (−3 %). The residual between model and data is pure noise except a short bump right after the start, caused by this θ bias.

With these estimates, SIMC (τc = θ) gives Kp = 1.11 and Ki = 0.23. On the true plant the controller reaches 1.98 % overshoot and 4.1 s settling; a load disturbance (d = −2) causes a 12 % dip that is removed within 12.9 s.

| Parameter | True | Estimated | Error |
|---|---|---|---|
| K | 2.0 | 2.00 | (nearly) 0 % |
| θ | 1.0 s | 1.09 s | +9 % |
| τ | 5.0 s | 4.85 s | −3 % |

![Model validation: identified model vs measured data, with residual](images/model_validation.png)

| Closed-loop metric (true plant) | Value |
|---|---|
| Overshoot (setpoint step) | 1.98 % |
| Settling time (±2 %) | 4.13 s |
| Max deviation after load disturbance | 12.1 % |
| Recovery time (±2 %) | 12.9 s |

### Robustness (±30 % model mismatch)
The controller was tuned from the identified model, but a real plant never matches its model exactly, and it might change over time (wear, temperature, load). To check how sensitive the tuning is, I kept the same Kp and Ki and ran them on plants where K, τ or θ was changed by ±30 %, one at a time.

All seven variants stayed stable and removed the load disturbance in about 12–14 s. The worst cases were K +30 % and θ +30 %, with about 11.4 % overshoot (nominal: 1.98 %). K −30 % and θ −30 % gave almost no overshoot but a slower response. With K +30 %, the same control input gives a stronger reaction than the controller was tuned for (the gains were tuned for K = 2). With θ +30 %, the controller sees the effect of its input later, so the integral keeps growing during the longer blind time and pushes too much. θ −30 % gives almost no overshoot because the dead time is shorter, so the controller sees the effect of its input sooner, and the integral builds up less before y reacts.

![Robustness responses](images/robustness_responses.png)

## Lessons learned
- **Windup:** an actuator limit alone made the response much worse (overshoot 10.2 % → 31.7 %), because the integral keeps growing while the actuator is saturated. Anti-windup is not optional in a real controller.
- **D is not always helpful:** on a first-order plant there are no oscillations to damp, so D only slows the rise and lets the integral grow more. D is useful for higher-order systems with oscillations.
- **Identification with noisy data:** the threshold for the dead time has to be above the noise (3σ), otherwise noise is mistaken for the real response. 
- **Validation:** the identified model is never exactly the true plant, so I tested the controller on the true plant and with ±30 % parameter changes, not only on my own model.
- **Testing:** a test can pass without checking anything. Two tests with the same name, or an assert outside the loop, still give a green result. Tests need to be checked too.

## How to run
## How to run
```bash
git clone https://github.com/Arun-Chirackal-Abraham/pid-simulation.git
cd pid-simulation
pip install -r requirements.txt
python -m pytest          # run the tests
```
Then open the notebooks in `notebook/` and run them in order, 01 to 06. In VS Code this works directly; without VS Code, install Jupyter first:
```bash
pip install jupyter
jupyter notebook
```

## Tests and CI
I wrote 8 tests for the controller and the plants. They check if the functions give the results I calculated by hand. For example, if the output is clipped at the limit, if clamping freezes the integral and lets it unwind again, if the derivative filter gives the expected values, and if the delayed plant really waits for the dead time.

On every push, GitHub Actions runs all the tests on a fresh machine. The badge at the top shows if they pass. So if I change the controller later for the Raspberry Pi bench, I will know right away if something broke.

## Next step
The next step is to run this controller on a real motor on my Raspberry Pi test bench. There I will do a real step test to identify the motor's K, τ and θ, tune it with SIMC and check how it works with real sensor noise and a real PWM limit.

I also plan a small Streamlit app where you can change the plant (K, τ, θ), choose P, PI or PID, set the actuator limit, turn anti-windup and the filter on or off, and directly see the response and the metrics.