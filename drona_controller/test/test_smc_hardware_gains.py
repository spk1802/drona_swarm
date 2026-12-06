import os

import yaml

from drona_controller.control import hw_plant_model as hw
from drona_controller.control.smc_stabilizer import SMC_PARAMS

HW_YAML = os.path.join(os.path.dirname(__file__), '..', 'config', 'hardware.yaml')


def _hw_smc():
    p = yaml.safe_load(open(HW_YAML))['/**']['ros__parameters']
    return {**SMC_PARAMS, **{k: v for k, v in p.items() if k.startswith('smc_')}}


def test_hardware_gains_are_not_the_sim_defaults():
    p = _hw_smc()
    assert p['smc_k_v'] < SMC_PARAMS['smc_k_v'] and p['smc_z_k'] < SMC_PARAMS['smc_z_k']


def test_model_reproduces_the_failed_flight_with_sim_gains():
    worst, med = hw.sweep(lambda: hw.smc_controller(SMC_PARAMS), T=20.0)
    assert med['thr_at_limit'] > 0.3 and med['tilt_p95'] > 10.0


def test_hardware_gains_hover_without_saturating():
    worst, med = hw.sweep(lambda: hw.smc_controller(_hw_smc()), T=20.0)
    assert worst['thr_at_limit'] == 0.0
    assert worst['tilt_p95'] < 5.0
    assert worst['xy_rms'] < 0.15 and worst['z_rms'] < 0.05


def test_hardware_gains_track_a_small_wave():
    worst, med = hw.sweep(lambda: hw.smc_controller(_hw_smc()), T=20.0, wave_amp=0.05)
    assert worst['thr_at_limit'] < 0.05 and med['z_rms'] < 0.05


def test_hardware_gains_tolerate_a_slow_tilt_response():
    slow = (0.9 * 0.78, 0.32, 0.10, 0.9, 0.35, 7.6, 1.0)
    rs = [hw.run(hw.smc_controller(_hw_smc()), slow, T=30.0, seed=s) for s in (0, 1)]
    assert max(r['xy_rms'] for r in rs) < 0.15 and max(r['tilt_p95'] for r in rs) < 5.0


def test_hw_task1_assembly_finishes_and_stays_slow():
    for plant in ((0.9, 0.25, 0.15, 0.9, 0.45, 7.6, 1.0), (0.9 * 0.78, 0.32, 0.10, 0.9, 0.35, 7.6, 1.0)):
        r = hw.fly_assembly(hw.smc_controller(_hw_smc()), plant, vf_speed=0.15, carrot_reset=0.5, form_tol=0.10)
        assert r['formed_s'] is not None and r['formed_s'] < 20.0
        assert r['speed_peak'] < 0.4 and r['resets'] == 0
