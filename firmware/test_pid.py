import unittest
from pid import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_response(self):
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
        out = pid.compute(setpoint=10.0, measured=7.0, dt=0.1)
        self.assertAlmostEqual(out, 6.0)

    def test_invalid_dt_raises(self):
        pid = PIDController(kp=1.0, ki=0.0, kd=0.0)
        with self.assertRaises(ValueError):
            pid.compute(setpoint=1.0, measured=0.0, dt=0.0)


if __name__ == "__main__":
    unittest.main()