import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from driving_lab.physics.suspension import AxleSuspension, SuspensionDynamics
from driving_lab.physics.vehicle import Parameters, Vehicle
from driving_lab.ui.garage_setup import vehicle_configuration


def suspension(**changes):
    axle = dict(hub_mass_kg=20, wheel_rate_n_m=32000,
                bump=[(0,0),(.1,150),(1.,600)], rebound=[(0,0),(.1,220),(1.,1050)])
    config = dict(front_suspension=axle, rear_suspension=axle, front_tyre_rate_n_per_m=140000,
                  rear_tyre_rate_n_per_m=140000, mass_kg=700, wheelbase_m=2.5,
                  front_weight_fraction=.5, front_track_m=1.5, rear_track_m=1.5,
                  pitch_inertia_kgm2=500.,roll_inertia_kgm2=220.)
    return Parameters.from_config(config | changes)


class SuspensionTests(unittest.TestCase):
    def test_horizontal_force_and_brake_reaction_at_flexible_axle(self):
        from dataclasses import replace
        base = suspension()
        front = replace(base.front_suspension, hub_forward_per_m=.08,
                        contact_inboard_per_m=-.06, upright_pitch_per_m=-.4,
                        flex_share=.75, flex_height_over_track=.2, flex_axis_rake=-.1)
        model = SuspensionDynamics(replace(base, front_suspension=front))
        forward, lateral, brakes = (100., -200., 0., 0.), (800., 400., 0., 0.), (10., 20., 0., 0.)
        left = .08*100 + .06*800 - .4*10
        right = .08*(-200) - .06*400 - .4*20
        hinge = .2*(800+400) + .05*(100+200)
        forces = model.jounce_forces(forward, lateral, brakes)
        self.assertAlmostEqual(sum(forces), left + right)
        self.assertAlmostEqual(.5*(forces[0]-forces[1]), .25*(left-right)*.5 + .75*hinge)
        self.assertEqual(forces[2:], [0., 0.])

    def test_camber_follows_contact_normal_chassis_roll_and_jounce(self):
        from dataclasses import asdict
        cfg = asdict(suspension())
        cfg["front_suspension"]["camber_per_m"] = -.5
        car = Vehicle(cfg)
        car.set_road_heights((0.,)*4)
        zero, tilted = (0., 1., 0.), (math.sin(.1), math.cos(.1), 0.)
        car.surface_normals = (tilted, tilted, zero, zero)
        base = ((0., 1.),)*4
        np.testing.assert_allclose(car.contact_camber(base)[:2],
                                   [-.1-.5*car.suspension.static_travel[0],
                                    .1-.5*car.suspension.static_travel[1]], atol=1.e-7)
        car.suspension.roll_rad = -.1
        np.testing.assert_allclose(car.contact_camber(base)[:2],
                                   [-.5*x for x in car.suspension.static_travel[:2]], atol=1.e-7)

    def test_stationary_flat_and_bank_start_in_equilibrium_after_reset(self):
        model = SuspensionDynamics(suspension())
        for heights in [(20.,)*4,(21.09,21.03,20.84,20.78)]:
            model.initialize(heights)
            first = model.snapshot()
            for _ in range(300):
                model.step(.002,heights,model.nominal)
            np.testing.assert_allclose(model.loads,model.nominal,atol=1e-6)
            np.testing.assert_allclose(model.travel_m,0.,atol=1e-9)
            self.assertAlmostEqual(model.body_height_m,first['body_height_m'])
            self.assertAlmostEqual(model.pitch_rad, (heights[0]-heights[2])/2.5)
            self.assertAlmostEqual(model.roll_rad, (heights[0]-heights[1])/1.5)
            self.assertAlmostEqual(model.vertical_acceleration,0.)

    def test_single_front_wheel_pulse_excites_heave_pitch_roll_and_settles(self):
        model = SuspensionDynamics(suspension())
        model.initialize((3.,)*4)
        loads,travels,pitches,rolls=[],[],[],[]
        base = model.body_height_m
        for j in range(1100):
            bump = .05*math.sin(math.pi*j/45)**2 if j<45 else 0.
            model.step(.002,(3.+bump,3.,3.,3.),model.nominal)
            loads.append(model.loads)
            travels.append(model.travel_m)
            pitches.append(model.pitch_rad)
            rolls.append(model.roll_rad)
        loads = np.array(loads)
        self.assertGreater(loads[:,0].max(), model.nominal[0]*1.8)
        self.assertGreater(np.ptp(np.array(travels)[:,0]),.02)
        self.assertGreater(max(pitches), .002)
        self.assertGreater(max(rolls), .004)
        self.assertGreaterEqual(loads.min(),0.)
        self.assertLess(abs(model.body_height_m-base),.002)

    def test_wheel_lift_and_landing_no_tension_and_finite(self):
        model = SuspensionDynamics(suspension())
        model.initialize((0.,)*4)
        self.assertEqual(model.step(.002,(-.45,)*4,model.nominal), (0.,)*4)
        self.assertAlmostEqual(model.body_height_m, model.cg, places=3)
        for _ in range(165):
            model.step(.002,(-.45,)*4,model.nominal)
        self.assertGreater(max(model.loads),0.)
        self.assertTrue(math.isfinite(model.vertical_acceleration))

    def test_damper_curves_use_distinct_rebound_and_bump(self):
        axle = suspension().front_suspension
        self.assertEqual(axle.damper_force(.1),150.)
        self.assertEqual(axle.damper_force(-.1),-220.)
        self.assertEqual(axle.damper_force(2),600.)
        with self.assertRaises(ValueError):
            AxleSuspension.from_config(dict(hub_mass_kg=20, wheel_rate_n_m=5000,
                                           bump=[(0,0),(.1,-2)], rebound=[(0,0),(1,1)]))

    def test_warm_tyre_equilibrium_and_load_transfer(self):
        p = suspension(front_tyre_cold_pressure_psi=20, rear_tyre_cold_pressure_psi=20,
                       front_tyre_pressure_spring_gain=4000, rear_tyre_pressure_spring_gain=4000)
        model = SuspensionDynamics(p)
        model.set_pressure([30.]*4)
        model.initialize([24.]*4)
        np.testing.assert_allclose(model.loads,model.nominal)
        target = model.nominal + [300.,300.,-100.,-100.]
        for _ in range(1800):
            model.step(.002,[24.]*4,target)
        np.testing.assert_allclose(model.loads,target,atol=2.)
        self.assertLess(model.pitch_rad,0.)

    def test_cosmic_torsion_units_and_damper_clicks(self):
        # Hub travel moves a rocker attachment 0.5 m from its transverse hinge.
        # One metre of relative hub travel twists the bar by two radians.
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            data = root/"data"
            data.mkdir()
            (data/"car.ini").write_text("[BASIC]\nTOTALMASS=700")
            axle = """TYPE=COSMIC
HUB_MASS=20
BODY_0_NAME=ARM
BODY_0_MIRROR=1
HJ0=AXIS
HJ0_BODY_B=ARM
HJ0_POS_A=-.5,0,-.5
HJ0_POS_B=.5,0,-.5
HJ1=TORSION
HJ1_BODY_A=ARM
HJ1_BODY_B=ARM
HJ1_POS_A=-.5,0,-.5
HJ1_POS_B=.5,0,-.5
DJ0=LINK
DJ0_BODY_A=ARM
DJ0_BODY_B=HUB_L
DJ0_POS_A=0,.3,0
DJ0_POS_B=0,0,0
"""
            text = ""
            for end in ("FRONT","REAR"):
                text += f"[{end}]\n"+axle+f"[{end}_COILOVER_0]\nBODY_B=HUB_L\nPOS_A=0,.6,0\nPOS_B=0,0,0\nRATE=45000\nMIN_LENGTH=.52\nMAX_LENGTH=.67\nEND_RATE=100000\nPRELOAD=.012\nBUMPSTOP_GAP=.025\nEND_VTAPER=.1\nEND_VMAX=.4\n"
                text += f"[{end}_TORSION_0]\nHINGE=TORSION\nRATE=7\n"
            (data/"suspensions.ini").write_text(text)
            (data/"tyres.ini").write_text("[FRONT]\nRATE=150000\n[REAR]\nRATE=150000")
            (data/"dampers.ini").write_text("[HEADER]\nENABLE=1\n[FRONT_C0]\nBUMP_SLOW_2=slow.lut\nBUMP_FAST_0=fast.lut")
            (data/"setup.ini").write_text("[DAMPER_BUMP_LF_C0]\nDEFAULT=2")
            (data/"slow.lut").write_text("0|0\n.05|100")
            (data/"fast.lut").write_text(".05|120\n.2|150")
            model = vehicle_configuration(root,None)
            spec = AxleSuspension.from_config(model["front_suspension"])
            self.assertAlmostEqual(spec.roll_link_n_m, math.degrees(7.)*4)
            self.assertAlmostEqual(spec.heave_link_n_m, 0.)
            self.assertAlmostEqual(spec.wheel_rate_n_m, 45000.)
            self.assertAlmostEqual(spec.damper_force(.2), 130.)
            self.assertAlmostEqual(spec.bump_gap_m,.08)
            self.assertAlmostEqual(spec.droop_gap_m,.07)
            self.assertAlmostEqual(spec.design_preload_n,540.)
            self.assertAlmostEqual(spec.end_release_mps,.4)
            self.assertEqual(spec.stop_force(.03,0.),(0.,0.))

    def test_hard_limits_and_independent_rubber_curve(self):
        base = dict(hub_mass_kg=20,wheel_rate_n_m=25000, bump=[(0,0),(1,100)],
                    rebound=[(0,0),(1,100)], bump_gap_m=.04,droop_gap_m=.06,stop_rate_n_m=200000,
                    end_taper_mps=.1,end_release_mps=.5,design_preload_n=500)
        a = AxleSuspension.from_config(base)
        self.assertAlmostEqual(a.static_travel(450),-.002)
        self.assertEqual(a.stop_force(.035,.3)[0],0.)
        self.assertAlmostEqual(a.stop_force(.05,.3)[0],2000.)
        self.assertAlmostEqual(a.stop_force(.05,-.3)[0],1000.)
        self.assertEqual(a.stop_force(.05,-.6)[0],0.)
        self.assertAlmostEqual(a.stop_force(-.07,-.3)[0],-2000.)
        self.assertAlmostEqual(a.stop_force(-.07,.3)[0],-1000.)
        self.assertEqual(a.stop_force(-.07,.6)[0],0.)
        # Malformed taper ordering cannot return rebound energy above the
        # declared release velocity or divide by a negative/zero interval.
        bad = AxleSuspension.from_config(base | dict(end_taper_mps=.8))
        self.assertEqual(bad.stop_force(.05,-.6)[0],0.)
        rubber = AxleSuspension.from_config(base | dict(rubber_gap_m=.01,
                                                      rubber_curve=[(0,0),(.01,100),(.03,900)]))
        self.assertAlmostEqual(rubber.stop_force(.03,.1)[0],500.)
        self.assertAlmostEqual(rubber.stop_force(.05,-.6)[0],900.)
        # Only half the stored end-stop energy returns at this unloading rate.
        q = np.linspace(.04,.06,101)
        positive = sum(a.stop_force(u,.3)[0] for u in q)
        negative = sum(a.stop_force(u,-.3)[0] for u in q)
        self.assertAlmostEqual(negative/positive,.5)

    def test_dwb_import_and_normal_vehicle_api(self):
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            data=root/'data'; data.mkdir()
            (data/'car.ini').write_text('[BASIC]\nTOTALMASS=700\nINERTIA=1.4,.6,2.1\n')
            springs='\nTYPE=DWB\nHUB_MASS=20\nSPRING_RATE=32000\nDAMP_BUMP=1500\nDAMP_REBOUND=2200\n'
            (data/'suspensions.ini').write_text('[BASIC]\nWHEELBASE=2.5\nCG_LOCATION=.5\n'
                                                 '[FRONT]'+springs+'[REAR]'+springs)
            (data/'tyres.ini').write_text('[FRONT]\nRATE=140000\n[REAR]\nRATE=140000\n')
            car=Vehicle(vehicle_configuration(root,None))
            self.assertEqual(car.parameters.front_suspension.wheel_rate_n_m,32000)
            self.assertTrue(car.set_road_heights((3,)*4)['suspension_active'])
            self.assertEqual(car.set_road_heights((3.03,3,3,3)),{})
            obs=car.step(0,0,0)
            self.assertGreater(obs['wheel_load_n'][0],obs['wheel_load_n'][1])
            self.assertGreater(obs['acceleration_body_z_g'],0.)
            car.reset(0,0,0)
            self.assertFalse(car.snapshot()['suspension_active'])
            self.assertEqual(Vehicle().set_road_heights((0,)*4),{})
