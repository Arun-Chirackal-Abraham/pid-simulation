import pytest
from delayed_plant_first_order import DelayedFirstOrderPlant

def test_delayed_plant_dead_time():
    plant = DelayedFirstOrderPlant(tau=5, K=2, theta=1)  
    outputs = []
    for i in range(300):
        outputs.append(plant.step(1, 0.01))
    assert outputs[99] == pytest.approx(0)      # still in the dead time
    assert outputs[100] == pytest.approx(0.004)      # the first step that sees u
    assert outputs[299] == pytest.approx(0.6598967725243547)   # about 2 s of response