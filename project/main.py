#!/usr/bin/env pybricks-micropython
"""
EV3 Pybricks MicroPython program for a 4-motor stretcher robot with 2 ultrasonic sensors.

Sequence:
1) Drive forward until the FRONT ultrasonic (S1) detects a person at <= 20 cm (200 mm). Stop.
2) Raise the up/down axis by +180 degrees. Stop.
3) Start the conveyor. While the REAR ultrasonic (S2) has NOT detected the person
   at the end, oscillate the steering piston by driving it to MECHANICAL LIMITS
   (stall detection) back and forth:
   - Run steering motor until STALL (end stop), back off a little, reverse, repeat.
   - As soon as S2 detects arrival (<= threshold, debounced), stop the conveyor.
4) Return steering → 0°, up/down → 0°, drive → 0°.

WIRING:
- Motor A: drive (powers 4 wheels)
- Motor B: up/down (lifter)
- Motor C: steering / piston crank
- Motor D: conveyor
- Sensor S1: Ultrasonic (FRONT) → stop drive at 200 mm
- Sensor S2: Ultrasonic (REAR)  → stop conveyor when close (debounced)

TUNING & SAFETY:
- If you overshoot 20 cm: set drive_stop = Stop.HOLD, lower acceleration/speed.
- For piston limits: keep steering_duty_limit LOW (20–35) to protect the mechanism.
- backoff_deg (e.g., 5–8°) releases pressure after stall before reversing.
- S2 debounce: require N consecutive close reads to avoid false triggers from noise/reflections.
"""

# ---- Imports ----
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, UltrasonicSensor
from pybricks.parameters import Port, Stop
from pybricks.tools import wait


class Robot:
    """Robot wrapper to keep the code organized and easy to modify."""

    def __init__(self):
        # Hub
        self.brick = EV3Brick()
        self.brick.speaker.beep()  # Beep on startup

        # ---- Motors ----
        self.drive_motor     = Motor(Port.A)  # 4-wheel drivetrain
        self.up_down_motor   = Motor(Port.B)  # lifter
        self.steering_motor  = Motor(Port.C)  # piston crank
        self.conveyor_motor  = Motor(Port.D)  # belt

        # ---- Sensors ----
        self.front_ultra = UltrasonicSensor(Port.S1)  # FRONT (stop at 200 mm)
        self.rear_ultra  = UltrasonicSensor(Port.S2)  # REAR  (arrival detection, debounced)

        # Reset angles so we can return to “home” precisely
        for m in (self.drive_motor, self.up_down_motor, self.steering_motor, self.conveyor_motor):
            m.reset_angle(0)

        # "Home" angles (assumed 0° at boot = mechanical home)
        self.home_drive_angle = 0
        self.home_up_down_angle = 0
        self.home_steering_angle = 0

        # ---- Drive config (tune to your build) ----
        # Smooth limits help a 4-wheel drive avoid slipping
        self.drive_motor.control.limits(speed=360, acceleration=360)  # deg/s, deg/s^2
        self.drive_speed_deg_s = 360
        self.drive_stop = Stop.BRAKE    # try Stop.HOLD if you overshoot

        # ---- Other axes speeds ----
        self.up_down_speed = 180        # deg/s
        self.conveyor_speed = 600       # deg/s

        # ---- Ultrasonic thresholds ----
        self.stop_distance_front_mm = 200  # 20 cm on S1
        self.stop_distance_rear_mm  = 80   # arrival threshold on S2 (tune to geometry; try 100 if flaky)

        # ---- Debounce for S2 ----
        self.s2_consecutive_needed = 4     # require 4 consecutive "close" reads
        self.s2_sample_interval_ms = 10    # 10 ms between samples

        # ---- Steering (piston) via stall detection ----
        self.steering_speed = 600          # deg/s while seeking the limit
        self.steering_duty_limit = 25      # % duty cap to avoid stressing the mechanism (20–35 typical)
        self.backoff_deg = 8               # degrees to back off after stall before reversing
        self.max_oscillations = 60         # safety cap if S2 never triggers

        # Internal: record how far the drive moved forward
        self.forward_drive_angle = 0

    # ----------------- Helpers -----------------

    def _ultra_at_or_closer_once(self, sensor: UltrasonicSensor, threshold_mm: int) -> bool:
        """Single check: True if ultrasonic reading is valid and <= threshold (in mm)."""
        d = sensor.distance()
        return (d is not None) and (d <= threshold_mm)

    def _ultra_at_or_closer_stable(self, sensor: UltrasonicSensor,
                                   threshold_mm: int,
                                   consecutive_needed: int,
                                   sample_interval_ms: int) -> bool:
        """
        Debounced check: return True only after 'consecutive_needed' consecutive readings
        at or closer than 'threshold_mm'. Samples spaced by 'sample_interval_ms'.
        Caps total samples to avoid long blocking.
        """
        count = 0
        # Limit to a reasonable number of attempts this call (e.g., up to ~12*10ms = 120ms)
        attempts_cap = consecutive_needed * 3
        attempts = 0
        while attempts < attempts_cap:
            if self._ultra_at_or_closer_once(sensor, threshold_mm):
                count += 1
                if count >= consecutive_needed:
                    return True
            else:
                count = 0
            attempts += 1
            wait(sample_interval_ms)
        return False

    # ----------------- Steps -----------------

    def drive_until_person_20cm(self):
        """Drive forward until FRONT ultrasonic reads <= 200 mm, then stop."""
        self.drive_motor.run(self.drive_speed_deg_s)
        while not self._ultra_at_or_closer_once(self.front_ultra, self.stop_distance_front_mm):
            wait(10)
        self.drive_motor.stop(self.drive_stop)
        self.forward_drive_angle = self.drive_motor.angle()

    def lift_up(self, deg=180):
        """Move the lifter by +deg (relative) and stop."""
        target = self.up_down_motor.angle() + deg
        self.up_down_motor.run_target(self.up_down_speed, target, then=Stop.BRAKE, wait=True)

    def _steering_seek_limit(self, direction: int):
        """
        Drive the steering motor toward a mechanical limit until stall, with a safe duty limit.
        `direction` should be +1 or -1.
        After stalling, back off a small angle to release the stall.
        """
        self.steering_motor.run_until_stalled(
            speed=self.steering_speed * direction,
            then=Stop.COAST,                     # coast at the limit before backing off
            duty_limit=self.steering_duty_limit  # limit torque for safety
        )
        # Back off a bit so it’s not pressed against the end-stop
        backoff_target = self.steering_motor.angle() - (self.backoff_deg * direction)
        self.steering_motor.run_target(self.steering_speed, backoff_target, then=Stop.BRAKE, wait=True)

    def steering_until_rear_detected_with_stall(self):
        """
        Start the conveyor, then oscillate the steering piston between its two mechanical
        end-stops (using stall detection) until the REAR ultrasonic detects arrival.
        Uses debounced S2 detection to improve reliability.
        """
        # Start belt
        self.conveyor_motor.run(self.conveyor_speed)

        direction = +1   # start seeking the "forward" end-stop
        oscillations = 0

        # Quick early check (in case the person is already there)
        if self._ultra_at_or_closer_stable(self.rear_ultra,
                                           self.stop_distance_rear_mm,
                                           self.s2_consecutive_needed,
                                           self.s2_sample_interval_ms):
            self.conveyor_motor.stop(Stop.BRAKE)
            return

        while True:
            # Seek one end until stall, back off
            self._steering_seek_limit(direction)
            direction *= -1
            oscillations += 1

            # Debounced check after each seek/backoff
            if self._ultra_at_or_closer_stable(self.rear_ultra,
                                               self.stop_distance_rear_mm,
                                               self.s2_consecutive_needed,
                                               self.s2_sample_interval_ms):
                break

            # Safety cap in case S2 never triggers
            if oscillations >= self.max_oscillations:
                self.brick.speaker.beep()
                break

            # Small wait to avoid hammering end-stops if the loop cycles very fast
            wait(10)

        # Stop the belt as soon as S2 detects arrival (or if timed out)
        self.conveyor_motor.stop(Stop.BRAKE)

    def return_to_start(self):
        """Return axes to their initial angles (0°)."""
        # Steering back to home (0°)
        self.steering_motor.run_target(self.steering_speed, self.home_steering_angle, then=Stop.BRAKE, wait=True)
        # Up/Down back to home (0°)
        self.up_down_motor.run_target(self.up_down_speed, self.home_up_down_angle, then=Stop.BRAKE, wait=True)
        # Drive back to start (0°)
        self.drive_motor.run_target(self.drive_speed_deg_s, self.home_drive_angle, then=Stop.BRAKE, wait=True)

    def run_sequence(self):
        """High-level sequence."""
        self.drive_until_person_20cm()                 # 1
        self.lift_up(182)                              # 2
        self.steering_until_rear_detected_with_stall() # 3 (stall-based oscillation + debounced S2)
        self.return_to_start()                         # 4


# ---- Entry point ----
if __name__ == "__main__":
    bot = Robot()
    bot.run_sequence()
