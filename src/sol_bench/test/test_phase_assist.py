import math
import unittest
from sol_bench.assist_model import Gate, windows, preload_current


class AssistTests(unittest.TestCase):
    def test_wrap_start_and_repeat(self):
        gate=Gate(windows('62–80%; 87.5–7%'))
        for p in (3,5,7,20,35,50,60,62):
            self.assertEqual(gate.sample(p),0)
        self.assertAlmostEqual(gate.sample(71),1)
        self.assertEqual(gate.sample(80),0)
        self.assertEqual(gate.sample(87.5),0)
        self.assertAlmostEqual(gate.sample(97.25),1)
        self.assertGreater(gate.sample(0),0)
        self.assertGreater(gate.sample(5),0)
        self.assertEqual(gate.sample(7),0)

    def test_start_midwindow_and_custom_peak(self):
        g=Gate(windows('21-49'),25)
        self.assertEqual(g.sample(30),0)
        self.assertEqual(g.sample(40),0)
        for p in (50,65,80,95,5,20,21):
            self.assertEqual(g.sample(p),0)
        self.assertAlmostEqual(g.sample(28),1)
        with self.assertRaises(ValueError):
            g.sample(26)

    def test_invalid(self):
        for s in ('87-7; 2-12','1-1','0-100','-1-5',''):
            with self.assertRaises(ValueError):
                windows(s)
        for p in (0,100,math.nan):
            with self.assertRaises(ValueError):
                Gate(windows('21-49'),p)

    def test_preload_current(self):
        self.assertEqual(preload_current(.3,5,5,.1,.5,1,.01),.3)
        self.assertAlmostEqual(preload_current(.3,3,5,.1,.5,1,.01),.305)
        self.assertEqual(preload_current(1,0,5,.1,.5,1,.01),1)
        self.assertEqual(preload_current(0,7,5,.1,.5,1,.01),0)
