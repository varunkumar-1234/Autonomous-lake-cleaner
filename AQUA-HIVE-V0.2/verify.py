"""Targeted verification for V0.2 CAD geometry, input deck generation, and controls."""
from collections import Counter
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from basin import Basin, Boat, Debris, move_debris, resolve, simulate
import cfd
from control import Controller
from geometry import SPEC, build, hull_faces, properties
from overset import overset
from thrusters import bollard_power

class EngineeringChecks(unittest.TestCase):
    def test_mesh_is_closed_with_consistent_face_orientation(self):
        incidence=Counter()
        directions=Counter()
        for a,b,c in hull_faces():
            for left,right in ((a,b),(b,c),(c,a)):
                pair=tuple(sorted((left,right)))
                directions[pair]+=1 if pair[0]==left else -1
                incidence[pair]+=1
        self.assertEqual(set(incidence.values()),{2})
        self.assertEqual(set(directions.values()),{0})

    def test_loaded_craft_matches_displacement_and_source_beam(self):
        hydro=properties()
        self.assertAlmostEqual(hydro["mass_kg"],255.)
        self.assertAlmostEqual(hydro["displaced_m3"]*998.2,255.,places=4)
        self.assertAlmostEqual(hydro["force_balance_error_n"],0,places=3)
        self.assertGreater(hydro["roll_gm_lower_bound_m"],0.)
        reports=[v for face in hull_faces() for v in face]
        self.assertAlmostEqual(max(p[1] for p in reports)-min(p[1] for p in reports),SPEC["beam_m"])

    def test_assets_are_parseable(self):
        with tempfile.TemporaryDirectory() as path:
            dest=Path(path)
            build(dest)
            self.assertEqual(ET.parse(dest/"model.sdf").findtext(".//mass"),"255")
            self.assertGreater((dest/"hulls.stl").stat().st_size,10_000)

    def test_pump_and_collector_inflows_are_paired(self):
        with tempfile.TemporaryDirectory() as path:
            root=Path(path)
            data=cfd.generate(root,full=True,hardware="pump",collector=True,hulls=3,jet_flow_l_s=2.)
            q=data["boundary_pump_flows_m3_s"]
            self.assertAlmostEqual(sum(value if goes_in else -value
                                       for value,goes_in in q.values()),0,places=9)
            mesh=(root/"system/snappyHexMeshDict").read_text()
            self.assertIn('"hull2.stl" {type triSurfaceMesh;',mesh)
            self.assertNotIn(".join",mesh)

    def test_overset_zones_and_stock_six_axis_solvers(self):
        with tempfile.TemporaryDirectory() as path:
            case=Path(path)
            overset(case,3,True,.25,"cross",.2,"coarse",.005)
            content=(case/"background"/"constant"/"dynamicMeshDict").read_text()
            self.assertEqual(content.count("motionSolver sixDoFRigidBodyMotion"),3)
            for i in range(3):
                self.assertIn(f"cellSet boatCells{i};",content)

    def test_contact_impulse_and_mouth_direction(self):
        item=Debris(0,"fragment",(0.,0.),(0.,0.,0.),(-1.,.2,0.))
        impulse=resolve(item,(1.,0.),.01,(0.,0.),1.)
        self.assertAlmostEqual(impulse[0],1.16)
        self.assertGreater(item.v[0],0)
        basin=Basin(.25,"following",0.,"clear",0.,False)
        item.p,item.v=(45.99,17,-.007),(1.,0.,0.)
        move_debris(item,basin,[],properties(),3,.02)
        self.assertEqual(item.status,"captured")
        self.assertGreater(item.captured_s,3)
        item.status,item.p,item.v="floating",(46.01,17,-.007),(-1.,0.,0.)
        move_debris(item,basin,[],properties(),3,.02)
        self.assertEqual(item.status,"floating")

    def test_controller_timestamps_and_sensor_only_input(self):
        sim=Controller(1)
        boat=Boat(0,(14.,17.))
        scan={"time_s":0,"vessels":[boat.state()],"observations":[
            {"id":5,"time_s":0,"position_m":[20.,17.,0.],"sigma_m":.15}],
            "current_estimate_m_s":[.1,0,0],"captures":[]}
        first=sim.tick(scan)[0]
        self.assertEqual(first["role"],"isolate")
        with self.assertRaises(ValueError):
            sim.tick(scan)
        scan.update(time_s=1.,observations=[],captures=[5])
        self.assertEqual(sim.tick(scan)[0]["role"],"search")

    def test_forward_and_reverse_motor_power_follow_independent_tables(self):
        self.assertEqual(bollard_power(0),0.)
        self.assertGreater(bollard_power(-80),bollard_power(80))
        self.assertAlmostEqual(bollard_power(-101.106561),983.1)

    def test_matched_integration_run_replays_and_accounts_for_debris(self):
        settings=dict(seed=41001,scenario="S01",fleet=3,speed=.25,heading="cross",ramp=4.,
                      hardware="pump",pump=.02,feedback=True,jets=True,particles=8,duration=5)
        a=simulate(settings)
        b=simulate(settings)
        self.assertEqual(a,b)
        self.assertEqual(sum(a[0]["counts"].values()),8)
        self.assertEqual(len(a[3]),153)


if __name__=="__main__":
    unittest.main(verbosity=2)
