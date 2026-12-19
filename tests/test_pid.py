import pytest
from pid_controller import PIDController

def test_first_call_pid1():
    pid = PIDController(2.0, 0.5, 0.1)
    assert pid.pid_calc(30, 25, 0.1) == pytest.approx(10.25)

def test_pid_sequence():
    pid1=PIDController(2.0, 0.5, 0.1)
    assert pid1.pid_calc(30,25,0.1) == pytest.approx(10.25)
    assert pid1.pid_calc(30,27,0.1) == pytest.approx(4.4)
    assert pid1.pid_calc(30,29,0.1) == pytest.approx(0.45)

def test_output_clipped_at_u_max():
    pid2=PIDController(2.0, 0.5, 0.1, u_max=5)
    assert pid2.pid_calc(30,24,0.1) == pytest.approx(5)

def test_clamping_freezes_integral():
    pid3=PIDController(2.0, 1.0, 0, u_max=5,antiwindup=True)
    for i in range(4):
      pid3.pid_calc(30,0,0.1) 
    assert pid3.integral_memory == pytest.approx(0)

def test_no_antiwindup_integral_grows():
    pid4=PIDController(2.0, 1.0, 0, u_max=5,antiwindup=False)
    for i in range(4):
          pid4.pid_calc(30,0,0.1) 
    assert pid4.integral_memory == pytest.approx(12)

def test_integral_unwinds_when_error_reverses():
    pid5=PIDController(1.0, 1.0, 0, u_max=5,antiwindup=True)
    pid5.integral_memory=20
    pid5.pid_calc(10,11,0.1)
    assert pid5.integral_memory == pytest.approx(19.9)

def test_filter_impulse_response():
    alpha=1/3
    pid6 = PIDController(kp=0, ki=0, kd=1, N=5)
    for k in range(7):
        y = -0.1* k                      
        out = pid6.pid_calc(0, y, 0.1)
        expected = 1 - (1 - alpha) ** k
        assert out == pytest.approx(expected)

def test_filter_impulse_response():
    pid = PIDController(kp=0, ki=0, kd=1, N=5)
    measurements = [0, -1, -1, -1]
    expected_values = [0, 10/3, 20/9, 40/27]
    for y, expected in zip(measurements, expected_values):
        out = pid.pid_calc(0, y,0.1 )
        assert out == pytest.approx(expected)






