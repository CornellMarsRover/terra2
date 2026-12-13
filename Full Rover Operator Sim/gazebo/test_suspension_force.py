#!/usr/bin/env python3
"""Check exact portable workbench reference and physical SDF model wiring."""

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from suspension_force import FourBar, Profile, wheel_force
from suspension_sdf import install_suspension

HERE = Path(__file__).resolve().parent
CASE = HERE / "suspension_workbench.example.json"


class SuspensionTest(unittest.TestCase):
    def setUp(self):
        self.cfg = Profile.read(CASE)
        self.fourbar = FourBar.read()

    def test_stock_force_at_derived_ride_matches_fourbar(self):
        self.assertAlmostEqual(self.fourbar.properties(0.)[0],.182516,places=5)
        self.assertAlmostEqual(self.fourbar.properties(0.)[1],.449581,places=5)
        for velocity,force in ((0.,120.012649),(.3,144.267433),(-.3,80.598625)):
            self.assertAlmostEqual(wheel_force(self.fourbar,self.cfg,0.,velocity),force,places=3)
        lo,hi=self.fourbar.travel(self.cfg)
        self.assertAlmostEqual(lo,-.016824168,places=7)
        self.assertAlmostEqual(hi,.101882308,places=7)

    def test_effective_rate_and_one_sided_damping(self):
        dx=.0001
        f=lambda q: wheel_force(self.fourbar,self.cfg,q,0.)
        self.assertAlmostEqual((f(dx)-f(-dx))/(2*dx),2183.,delta=3.)
        compression=replace(self.cfg,compression_n_s_m=0.)
        rebound=replace(self.cfg,rebound_n_s_m=0.)
        for v,c in ((.3,compression),(-.3,rebound)):
            self.assertAlmostEqual(wheel_force(self.fourbar,c,0.,v),f(0.))
        self.assertAlmostEqual(wheel_force(self.fourbar,compression,0.,-.3),80.598625,places=3)
        self.assertAlmostEqual(wheel_force(self.fourbar,rebound,0.,.3),144.267433,places=3)

    def test_guarded_unrealistic_inputs(self):
        for field,v in (("tire_stiffness_n_m",0.),("preload_m",2.),("spring_n_m",float("nan"))):
            with self.subTest(field=field),self.assertRaises(ValueError):
                replace(self.cfg,**{field:v})
        self.assertEqual(wheel_force(self.fourbar,self.cfg,0.,200.),2000.)
        self.assertEqual(wheel_force(self.fourbar,self.cfg,0.,-200.),-2000.)

    def test_optional_structural_model_preserves_names_and_mass(self):
        m=ET.Element("model")
        def link(name):
            p=ET.SubElement(m,"link",name=name)
            i=ET.SubElement(p,"inertial")
            ET.SubElement(i,"mass").text="10"
            return p
        chassis=link("sim_chassis")
        geometry={"corners":{}}
        for name in ("front_left","front_right","rear_left","rear_right"):
            geometry["corners"][name]={"steer_xyz":[.4,.3,.3],"hub_from_steer":[0,0,-.15]}
            guard=ET.SubElement(chassis,"collision",name="guard_"+name+"_housing")
            ET.SubElement(guard,"pose").text=".4 .3 .4 0 0 0"
            for kind in ("steer","wheel"):
                n=name+"_"+kind
                link(n)
                j=ET.SubElement(m,"joint",name=n+"_joint")
                ET.SubElement(j,"parent").text="sim_chassis"
                ET.SubElement(j,"pose").text="0 0 0 0 0 0"
        with tempfile.TemporaryDirectory() as folder:
            install_suspension(m,Path(folder),geometry,CASE,True,compiler=lambda p:p/"test.so")
        self.assertEqual(sum(float(x.text) for x in m.findall("link/inertial/mass")),90.)
        self.assertEqual(m.findtext("joint[@name='rear_left_steer_joint']/parent"),
                         "rear_left_suspension_carrier")
        self.assertEqual(m.findtext("joint[@name='rear_left_wheel_joint']/parent"),
                         "rear_left_tire_carrier")
        self.assertEqual(float(m.findtext("joint[@name='rear_left_tire_deflection_joint']/axis/dynamics/spring_stiffness")),24000.)
        self.assertIsNotNone(m.find("link[@name='rear_left_suspension_carrier']/collision"))
        self.assertEqual(m.find("plugin").get("name"),"terra::SuspensionSystem")


if __name__ == "__main__":
    unittest.main()
