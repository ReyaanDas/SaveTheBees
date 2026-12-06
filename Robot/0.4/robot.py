from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Port, Direction, Stop, Color, Button
from pybricks.robotics import DriveBase
from pybricks.tools import wait, hub_menu, StopWatch
from umath import pi, sqrt

# =============================================================================
# REUSABLE ROBOT CLASS (Generic Framework)
# =============================================================================
class Robot:
    """
    Modular robot framework for FLL. 
    Compatible with Spike Prime and Mindstorms Hubs using Pybricks 3.5.
    """
    def __init__(self, left_m_port, right_m_port, 
                 attach_l_port=None, attach_r_port=None, 
                 line_l_port=None, line_r_port=None,
                 wheel_dia=56, axle_track=114, 
                 base_speed=300, base_accel=800):
        
        #Calculation Max Stright speed 1000 deg/s/360 deg * pi * wheel_dia_mm = 488 mm/s
        self.hub = PrimeHub()
        self.wheel_dia = wheel_dia
        self.axle_track = axle_track

        # 1. Battery Health Check       
        voltage = self.hub.battery.voltage()
        print("Battery:", voltage, "mV")
        if voltage < 7400:
            self.hub.light.on(Color.RED)
            print("WARNING: Low Battery! Swap before match.")
        else:
            self.hub.light.on(Color.GREEN)

        # --- Helper function to safely connect devices ---
        def safe_init(device_class, port, *args, **kwargs):
            if port is None: return None
            try:
                return device_class(port, *args, **kwargs)
            except OSError:
                print("WARNING: Device on Port", port, "is NOT connected. Skipping.")
                return None

        # --- Drive Hardware ---
        # 2. Initialize Drive Motors (Crucial) ---
        self.left_motor = safe_init(Motor, left_m_port, Direction.COUNTERCLOCKWISE)
        self.right_motor = safe_init(Motor, right_m_port)

        # Initialize DriveBase only if both drive motors exist
        if self.left_motor and self.right_motor:
            self.drive_base = DriveBase(self.left_motor, self.right_motor, wheel_dia, axle_track)
            self.drive_base.use_gyro(True)
            # Set Global Defaults for the Season
            # Settings: (straight_speed, straight_accel, turn_rate, turn_accel)
            self.drive_base.settings(straight_speed=base_speed, 
                                     straight_acceleration=base_accel,
                                     turn_rate=150, 
                                     turn_acceleration=300)
        else:
            self.drive_base = None
            print("CRITICAL: Drive motors missing. DriveBase disabled.")

        
        # 3. Initialize Optional Hardware ---
        self.left_attach = safe_init(Motor, attach_l_port)
        self.right_attach = safe_init(Motor, attach_r_port)
        self.line_l = safe_init(ColorSensor, line_l_port)
        self.line_r = safe_init(ColorSensor, line_r_port)

        print("Initialization Complete. Battery:", self.hub.battery.voltage(), "mV")

    # -------------------------------------------------------------------------
    # UTILITIES
    # -------------------------------------------------------------------------
    def deg_to_mm(self, degrees):
        """Drive based on wheel rotation (360 = one full wheel turn)."""
        return (degrees / 360) * (self.wheel_dia * pi)

    def reset(self, angle=0):
        """High-speed reset for 2025 matches. Handles 'not stationary' errors."""
        if not self.drive_base: return
        
        # 1. Stop motors so they don't vibrate the gyro
        self.drive_base.stop()
        
        # 2. Wait 200ms to let hand vibrations from the button press stop
        wait(200) 
        
        try:
            # 3. Attempt a standard reset
            self.drive_base.reset(0, angle)
        except Exception:
            # 4. If it fails due to vibration, force a reset anyway 
            # to keep the mission running during a match
            print("Gyro Reset forced despite vibration.")
            self.drive_base.reset(0, angle)
        self.planned_heading = angle   # where the robot SHOULD face (used by turn_right/turn_left)
            
        self.hub.light.on(Color.CYAN)

    def reset_gyro(self, angle=0):
        """Zeroes heading. Use cyan light to show calibration is done."""
        if not self.drive_base: return        
        self.drive_base.use_gyro(True)
        # Wait until robot is perfectly still
        while not self.hub.imu.stationary():
            wait(50)
        self.drive_base.reset(0, angle)
        self.hub.light.on(Color.CYAN)

    def wait_for_gyro(self, timeout=1000):
        """Quick check for gyro stability with a 1-second max wait."""
        timer = StopWatch()
        while not self.hub.imu.stationary():
            if timer.time() > timeout:
                print("Gyro Warning: Settle timeout reached.")
                break
            wait(50)
        self.hub.light.on(Color.GREEN)

    # -------------------------------------------------------------------------
    # MENU & MISSION SELECTOR
    # -------------------------------------------------------------------------
    def run_mission(self, mission_id):
        """This must be defined in your yearly main.py file."""
        raise NotImplementedError("You must define run_mission(self, mission_id) in main.py")

    def main_menu(self, mission_list):
        """Modular memory menu for 2025 Unearthed."""
        last_run = mission_list[0]
        
        while True:
            # CLEANUP: Ensure no buttons are still held from a previous mission stop
            while any(self.hub.buttons.pressed()):
                wait(10)
            # Disable stop button to use Center for selection
            self.hub.system.set_stop_button(None)
            self.hub.display.char(str(last_run))
            self.hub.light.on(Color.CYAN)

            # Wait for button press
            pressed = []
            while not any(pressed):
                pressed = self.hub.buttons.pressed()
                wait(10)
            
            # Debounce: Wait for finger to leave the button
            while any(self.hub.buttons.pressed()):
                wait(10)

            # Handle Navigation
            if Button.BLUETOOTH in pressed:
                # Exit program so new code can be downloaded without powering off
                print("Menu exited.")
                return
            elif Button.LEFT in pressed:
                idx = (mission_list.index(last_run) - 1) % len(mission_list)
                last_run = mission_list[idx]
            elif Button.RIGHT in pressed:
                idx = (mission_list.index(last_run) + 1) % len(mission_list)
                last_run = mission_list[idx]
            elif Button.CENTER in pressed:
                # Enable Emergency Stop for the run
                self.hub.system.set_stop_button(Button.CENTER)
            # Wait for release before starting mission
                while any(self.hub.buttons.pressed()):
                    wait(10)
                self.hub.display.off()

                try:
                    print("Starting Mission:", last_run)
                    self.run_mission(last_run)
                
                except SystemExit:
                    # Catch the Stop button press
                    print("Aborted.")
                    if self.drive_base: self.drive_base.stop()
                    self.hub.light.on(Color.RED)
                    wait(100)
                except Exception as e:
                    # Catch coding errors (like the speed 800 error)
                    print("RUN ERROR:", e)
                    self.hub.light.on(Color.ORANGE)
                    wait(100)
                else:
                    # Run finished normally - show the NEXT run, ready to press.
                    # (After a stop or an error it stays on the same run, to retry.)
                    idx = (mission_list.index(last_run) + 1) % len(mission_list)
                    last_run = mission_list[idx]

    # -------------------------------------------------------------------------
    #  NAVIGATION & DRIVE FUNCTIONS
    # -------------------------------------------------------------------------
    def drive(self, distance, speed=None, power=None, accel=None, gyro=True, stall=False, torque_limit=40, wait_for=True, timeout=1500, then=Stop.BRAKE): #default is HOLD
        """
        Integrated Movement Logic.
        - power (1-100): Overrides speed to match Spike Block Coding feel.
        - timeout (ms): Prevents getting stuck if the robot crashes.
        """
        if not self.drive_base: return
        
        # Save original settings to restore them after the move
        orig_settings = self.drive_base.settings()
        # Max physical limits: (max_speed, max_accel, max_actuation)
        max_limits = self.drive_base.distance_control.limits()
        max_phys_speed = max_limits[0] 
        max_phys_accel = max_limits[1]

        # This ensures there is always room for the gyro to steer. 
        # without this robot was swinging to left on a stright line 
        # since there was no room to correct the steering errors at max power.
        safe_max_speed = max_phys_speed * 0.9 
        # Calculate max mm/s for this robot (roughly 500-600 mm/s)
        # We 'overdrive' the regulator to act like raw power
        # 1000 is a 'virtual' max to ensure the motor pushes as hard as possible
        max_speed = 1000 
        
        # Determine settings for THIS move
        if power is not None:
            # Scaling power (1-100) to a high mm/s value
            move_speed = (power / 100) * safe_max_speed 
            move_accel = accel if accel is not None else min(2000, max_phys_accel) # High accel for 'snappy' power feel
        else:
            move_speed = speed if speed else orig_settings[0]
            move_accel = accel if accel else orig_settings[1]

        # AApply settings with Safety Clamping to prevent ValueError
        # We MUST pass integers or floats, and they MUST be within limits
        self.drive_base.settings(
            straight_speed=min(move_speed, safe_max_speed),
            straight_acceleration=min(move_accel, max_phys_accel),
            turn_rate=orig_settings[2],
            turn_acceleration=orig_settings[3]
        )

        # Save original motor limits
        orig_left_limit = self.left_motor.control.limits()
        orig_right_limit = self.right_motor.control.limits()

        if stall:
            # LOWER the torque limit so motors stop spinning when they hit a wall
            # Standard limit is 100%. Set to 30-40% for sensitive wall hitting.
            self.left_motor.control.limits(torque=torque_limit)
            self.right_motor.control.limits(torque=torque_limit)

        self.drive_base.use_gyro(gyro)
        if not stall and not wait_for:
            self.drive_base.straight(distance, wait=False, then=then)
        elif not stall:
            # straight() waits until the full distance is reached - if the robot is
            # pushing on a model it never gets there and the program froze.
            # Give up after double the expected time (+2 s) and carry on.
            self.drive_base.straight(distance, wait=False, then=then)
            expected_ms = abs(distance) / min(move_speed, safe_max_speed) * 1000
            timer = StopWatch()
            while not self.drive_base.done():
                if timer.time() > expected_ms * 2 + 2000:
                    print("drive", distance, "timed out at", self.drive_base.distance())
                    self.drive_base.brake()
                    break
                wait(10)
        else:
            self.drive_base.straight(distance, wait=False)
            timer = StopWatch()
            while not self.drive_base.done():
                if self.drive_base.stalled() or timer.time() > timeout: break 
                wait(10)
                # Manually apply the stop behavior after stall
            self.drive_base.stop() # Actively holds position
        # Restore the original global settings
        self.drive_base.settings(*orig_settings)
        # RESTORE original limits for normal high-power driving
        self.left_motor.control.limits(torque=orig_left_limit[2])
        self.right_motor.control.limits(torque=orig_right_limit[2])

    def arc(self, radius, distance=None, angle=None, speed=None, accel=None, power=50, wait_for=True):
        """
        Drives in a curved path. (New in Pybricks 3.6)
        - radius: (+) to curve right, (-) to curve left.
        - distance: Length of the arc path in mm.
        - angle: Degrees of the arc rotation.
        """
        if not self.drive_base: return
        self.drive_base.use_gyro(False) #  Arcs require gyro OFF in 3.6
        
        orig_settings = self.drive_base.settings()
        # Max physical limits: (max_speed, max_accel, max_actuation)
        max_limits = self.drive_base.distance_control.limits()
        max_phys_speed = max_limits[0] 
        max_phys_accel = max_limits[1]
        # Determine settings for THIS move
        if power is not None:
            # Scaling power (1-100) to a high mm/s value
            move_speed = (power / 100) * max_phys_speed 
            move_accel = accel if accel is not None else min(2000, max_phys_accel) # High accel for 'snappy' power feel
        else:
            move_speed = speed if speed else orig_settings[0]
            move_accel = accel if accel else orig_settings[1]

        # AApply settings with Safety Clamping to prevent ValueError
        # We MUST pass integers or floats, and they MUST be within limits
        self.drive_base.settings(
            straight_speed=min(move_speed, max_phys_speed),
            straight_acceleration=min(move_accel, max_phys_accel),
            turn_rate=orig_settings[2],
            turn_acceleration=orig_settings[3]
        )
        
        # 3.6 arc function: Must specify either distance or angle, not both
        self.drive_base.arc(radius, distance=distance, angle=angle, wait=wait_for)

        self.drive_base.settings(*orig_settings)
        self.drive_base.use_gyro(True)        

    def turn_to(self, target_angle, speed=150, gyro=True, accel=None):
        """
        Turns to an absolute compass heading (0, 90, 180, 270).
        - accel: turn acceleration in deg/s² (lower = smoother, e.g. 150 for a heavy robot).
        """
        self.drive_base.use_gyro(gyro)

        orig_settings = self.drive_base.settings()
        if accel:
            self.drive_base.settings(
                straight_speed=orig_settings[0],
                straight_acceleration=orig_settings[1],
                turn_rate=orig_settings[2],
                turn_acceleration=accel
            )

        # Own gyro loop: drive_base.turn() was ending early (~8° short), so we
        # keep turning until the gyro actually reads the target.
        timer = StopWatch()
        while timer.time() < 3000:
            error = target_angle - self.drive_base.angle()
            if abs(error) < 0.5: break
            # Slow down near the target, but never below 40 deg/s (too slow stutters)
            rate = max(40, min(speed, abs(error) * 4))
            self.drive_base.drive(0, rate if error > 0 else -rate)
            wait(10)
        # Brake right away (stop() coasts first, so the robot slid past by a varying amount)
        self.drive_base.brake()
        self.planned_heading = target_angle

        # Restore the original global settings
        self.drive_base.settings(*orig_settings)

    def gyro_turn(self, degrees, speed=100, accel=None, min_rate=40):
        """
        Turns in place relative to the CURRENT heading, using the gyro loop
        (finishes accurately and brakes - replaces turn_by run by run).
        - degrees: (+) turns right, (-) turns left.
        - speed: turn rate in deg/s.
        - accel: how fast it speeds up / slows down, deg/s² (default 400, lower = smoother).
        - min_rate: slowest turn speed, deg/s (default 40). Lower (e.g. 20) = softer
          start/stop on small turns, which otherwise jerk at 40 the whole way.

        Examples:
            self.gyro_turn(20)                          # 20° right, speed 100
            self.gyro_turn(-90, speed=80)               # 90° left, a bit slower
            self.gyro_turn(125, speed=80, accel=150)    # smooth turn for a heavy robot
        """
        if not self.drive_base: return
        # Runs the wheel motors directly and reads the hub gyro directly.
        # Going through the drive base made it first "fix" the heading left over
        # from the previous drive, so the robot twitched the wrong way before turning.
        self.drive_base.stop()

        # Robot turn rate (deg/s) -> wheel speed (deg/s)
        wheel_per_robot_deg = self.axle_track / self.wheel_dia

        # Smooth speed profile: speed up gently at the start, slow down gently at
        # the end (was jumping straight to full speed, then crawling into the target)
        if not accel: accel = 400

        start = self.hub.imu.heading()
        target = start + degrees
        direction = 1 if degrees > 0 else -1   # 1 = right, -1 = left
        timer = StopWatch()
        while timer.time() < 3000:
            # Degrees still to go in the turn direction. Stops as soon as it gets
            # there (or overshoots) - never turns back, so no left-right wobble.
            remaining = (target - self.hub.imu.heading()) * direction
            if remaining < 0.5: break
            ramp_up = min_rate + accel * timer.time() / 1000      # speeding up
            ramp_down = sqrt(2 * accel * remaining)         # slowing down to stop at target
            # Never below min_rate (default 40 deg/s - too slow stutters)
            rate = max(min_rate, min(speed, ramp_up, ramp_down))
            wheel = rate * wheel_per_robot_deg * direction
            self.left_motor.run(wheel)     # right turn: left wheel forward, right back
            self.right_motor.run(-wheel)
            wait(10)
        self.left_motor.brake()
        self.right_motor.brake()

        # Hand over to the drive base with the gyro ON, so it reads the exact gyro
        # heading. (reset() with gyro off cut the angle to whole degrees, e.g.
        # -48.81 -> -48, and the next drive steered ~1° to "fix" it.)
        self.drive_base.use_gyro(True)

        self.planned_heading = target
        print("gyro_turn", degrees, "| start", start, "| target", target,
              "| end", self.hub.imu.heading())

    def gyro_turn_to(self, heading, speed=100, accel=None, min_rate=40):
        """
        Turns to an exact gyro heading (0 = where the robot pointed at the start
        of the run, + right, - left). Same smooth turn as gyro_turn, but any drift
        from earlier drives is cancelled, so errors don't add up over the run.

        Examples:
            self.gyro_turn_to(-90)                  # face exactly -90
            self.gyro_turn_to(-50, speed=150)       # faster
        """
        self.gyro_turn(heading - self.hub.imu.heading(), speed=speed, accel=accel, min_rate=min_rate)

    def turn_by(self, degrees, speed=150, accel=None, gyro=True):
        """
        Turns in place relative to the CURRENT heading.
        - degrees: (+) turns right, (-) turns left.
        - speed: turn rate in deg/s (e.g. 50 = slow/precise, 300 = fast).
        """
        if not self.drive_base: return
        self.drive_base.use_gyro(gyro)

        orig_settings = self.drive_base.settings()
        self.drive_base.settings(
            straight_speed=orig_settings[0],
            straight_acceleration=orig_settings[1],
            turn_rate=speed,
            turn_acceleration=accel if accel else orig_settings[3]
        )

        self.drive_base.turn(degrees)
        if getattr(self, "planned_heading", None) is not None:
            self.planned_heading += degrees

        # Restore the original global settings
        self.drive_base.settings(*orig_settings)

    def turn_right(self, degrees, speed=100, accel=None, min_rate=40):
        """
        Turns right by 'degrees' - from where the robot SHOULD be facing (after
        the last turn), not where it drifted to. So small drift from drives
        gets fixed at every turn and doesn't add up over the run.

        Examples:
            self.turn_right(35)                         # 35° right
            self.turn_right(90, speed=60, accel=150)    # slower, gentler
        """
        self._turn_from_plan(abs(degrees), speed, accel, min_rate)

    def turn_left(self, degrees, speed=100, accel=None, min_rate=40):
        """Turns left by 'degrees' - same as turn_right, other way.
            self.turn_left(45)
        """
        self._turn_from_plan(-abs(degrees), speed, accel, min_rate)

    def _turn_from_plan(self, degrees, speed, accel, min_rate=40):
        plan = getattr(self, "planned_heading", None)
        if plan is None: plan = self.hub.imu.heading()
        self.gyro_turn_to(plan + degrees, speed=speed, accel=accel, min_rate=min_rate)

    # -------------------------------------------------------------------------
    # INDEPENDENT WHEEL CONTROL (DIFFERENT SPEEDS)
    # -------------------------------------------------------------------------

    def turn_to_tank(self, target_angle, left_speed, right_speed):
        """
        Drives wheels at independent speeds until an absolute heading is reached.
        """
        if not self.drive_base: return
        self.drive_base.use_gyro(True)
        
        current_angle = self.drive_base.angle()
        
        # Start motors
        self.left_motor.run(left_speed)
        self.right_motor.run(right_speed)
        
        # Wait for angle
        if target_angle > current_angle:
            while self.drive_base.angle() < target_angle:
                wait(10)
        else:
            while self.drive_base.angle() > target_angle:
                wait(10)
                
        self.drive_base.stop()

    def move_tank(self, left_speed, right_speed, time_ms):
        """
        Runs left and right motors at different RAW speeds for a set time.
        Useful for squaring on walls or manual curves.
        """
        self.left_motor.run(left_speed)
        self.right_motor.run(right_speed)
        wait(time_ms)
        self.drive_base.stop()

    def drive_curve(self, distance, turn_rate, speed=None, accel=None, power=None, wait_for=True):
        """
        Moves forward at a set speed while curving at a set turn rate.
        Different wheel speeds are calculated automatically by the DriveBase.
        """
        self.drive_base.use_gyro(False) # Turn gyro off so it doesn't fight the curve
        self.drive_base.reset()
        orig_settings = self.drive_base.settings()
        # Max physical limits: (max_speed, max_accel, max_actuation)
        max_limits = self.drive_base.distance_control.limits()
        max_phys_speed = max_limits[0] 
        max_phys_accel = max_limits[1]
        # Determine settings for THIS move
        if power is not None:
            # Scaling power (1-100) to a high mm/s value
            move_speed = (power / 100) * max_phys_speed 
            move_accel = accel if accel is not None else min(2000, max_phys_accel) # High accel for 'snappy' power feel
        else:
            move_speed = speed if speed else orig_settings[0]
            move_accel = accel if accel else orig_settings[1]

        # AApply settings with Safety Clamping to prevent ValueError
        # We MUST pass integers or floats, and they MUST be within limits
        self.drive_base.settings(
            straight_speed=min(move_speed, max_phys_speed),
            straight_acceleration=min(move_accel, max_phys_accel),
            turn_rate=orig_settings[2],
            turn_acceleration=orig_settings[3]
        )

        # Check if distance is negative to determine direction
        actual_speed = move_speed if distance >= 0 else -move_speed
        
        # Start moving with the correct direction
        self.drive_base.drive(actual_speed, turn_rate)

        self.drive_base.drive(actual_speed, turn_rate)
        
        if wait_for:
            while abs(self.drive_base.distance()) < abs(distance):
                wait(10)
            self.drive_base.stop()
            self.drive_base.use_gyro(True)
        # Restore the original global settings
        self.drive_base.settings(*orig_settings)

    def push(self, distance, power=40, timeout=4000):
        """
        Slow, strong push using raw motor power (like SPIKE 'start motor at % power').
        - distance: mm, (+) forward, (-) backward.
        - power (0-100): pushing force. Robot slows down under load instead of giving up.
        - timeout (ms): stops if the robot gets stuck.
        """
        if not self.drive_base: return
        self.drive_base.stop()

        # Convert mm to wheel degrees
        target = abs(distance) / (self.wheel_dia * pi) * 360
        direction = 1 if distance > 0 else -1
        start_left = self.left_motor.angle()
        start_right = self.right_motor.angle()
        start_heading = self.hub.imu.heading()

        timer = StopWatch()
        while timer.time() < timeout:
            travelled = (abs(self.left_motor.angle() - start_left) +
                         abs(self.right_motor.angle() - start_right)) / 2
            if travelled >= target: break
            # Steer with the gyro: drifted right (+) -> slow left wheel, speed up right
            steer = (self.hub.imu.heading() - start_heading) * 3
            self.left_motor.dc(max(-100, min(100, direction * power - steer)))
            self.right_motor.dc(max(-100, min(100, direction * power + steer)))
            wait(10)
        print("push: moved", int(travelled), "of", int(target), "wheel deg in", timer.time(), "ms")

        self.left_motor.brake()
        self.right_motor.brake()

    # -------------------------------------------------------------------------
    #  LINE SENSING & SQUARING
    # -------------------------------------------------------------------------
    def square_on_line(self, speed):
        """Stops each motor independently when its sensor sees black."""
        if not (self.line_l and self.line_r): return
        self.left_motor.run(speed)
        self.right_motor.run(speed)
        l_done = r_done = False
        while not (l_done and r_done):
            if self.line_l.reflection() < 20: 
                self.left_motor.stop(); l_done = True
            if self.line_r.reflection() < 20: 
                self.right_motor.stop(); r_done = True
            wait(5)
        self.drive_base.reset(0, 0) # Robot is now perfectly straight

    def square_on_wall(self, speed, time_ms):
        """Aligns the robot against a wall using a timed move."""
        # 1. Disable gyro so it doesn't fight the physical alignment
        self.drive_base.use_gyro(False)
    
        # 2. Drive into the wall (e.g., speed -100 to back up)
        # We use independent motor control or drive() to allow slipping
        self.drive_base.drive(speed, 0)
    
        # 3. Wait for the wheels to slip and the robot to straighten
        from pybricks.tools import wait
        wait(time_ms)
    
        # 4. Stop and re-enable gyro with a fresh heading
        self.drive_base.stop()
        self.reset_gyro() # This sets the current heading as 0

    def square_until_stalled(self, speed, torque_limit=30):
        # 1. Drive both motors towards the wall together
        # We use a distance slightly longer than needed so it definitely hits
        # We set wait=False so we can monitor the stall manually
        self.drive_base.use_gyro(False)
        self.drive_base.straight(-200, wait=False) 

        # 2. Wait until the DriveBase hits the wall
        from pybricks.tools import wait
        while not self.drive_base.stalled():
            wait(10)
        
        # 3. Now that we are at the wall, stop the DriveBase 
        # and "snug" each motor individually to perfectly square
        self.drive_base.stop()
        self.left_motor.run_until_stalled(-speed, duty_limit=torque_limit)
        self.right_motor.run_until_stalled(-speed, duty_limit=torque_limit)

        self.drive_base.stop()
        self.reset_gyro()

    def square_until_stalled_raw(self, speed=150, power=25, timeout=1500):
        """
        Most reliable squaring: uses raw DC power to prevent wheel spin.
        - power (0-100): 25 is usually perfect for FLL mats.
        """
        from pybricks.tools import wait, StopWatch
        timer = StopWatch()

        # 1. Stop DriveBase to take manual control of motors
        self.drive_base.stop()
        self.drive_base.use_gyro(False)

        # 2. Use dc() for a 'gentle' constant push toward the wall
        # Negative power drives the robot backwards
        self.left_motor.dc(-power)
        self.right_motor.dc(-power)

        # 3. Wait until the robot is physically blocked by the wall
        #wait(500) # Minimum time to ensure it started moving
        while timer.time() < timeout:
            # Detect hit: motor speed drops below 10 deg/s
            if abs(self.left_motor.speed()) < 10 and abs(self.right_motor.speed()) < 10:
                break
            wait(10)

        # 4. 'Click-Click' Alignment (Sequential Snug)
        # This pulls each side individually to be perfectly 90 degrees
        self.left_motor.run_until_stalled(-speed, duty_limit=power)
        self.right_motor.run_until_stalled(-speed, duty_limit=power)

        # 5. Stop and reset gyro
        self.drive_base.stop() 
        self.reset_gyro()

    def square_back_raw_power(self, power=25, time_ms=1500):
        """
        Squares the robot using raw power (duty cycle).
        This is the most reliable way to prevent wheel spin.
        """
        # 1. Stop the DriveBase to take manual control of motors
        self.drive_base.stop()
        self.drive_base.use_gyro(False)

        # 2. Apply a fixed power (Duty Cycle) to both motors
        # Using a negative value to go backwards
        # Power 20-30 is usually enough to align without spinning
        self.left_motor.dc(-power)
        self.right_motor.dc(-power)

        # 3. Wait for the robot to physically straighten against the wall
        from pybricks.tools import wait
        wait(time_ms)

        # 4. Stop motors and lock them in place
        self.left_motor.stop()
        self.right_motor.stop()
        
        # 5. Reset the gyro now that we are perfectly flat against the wall
        self.reset_gyro()

    # -------------------------------------------------------------------------
    # ATTACHMENTS (MULTI-TASKING)
    # -------------------------------------------------------------------------
    # TODO(speed): power is scaled from the DRIVE BASE speed limit (488) instead of the
    # attachment motor's own limit (~1000 deg/s), so attachments run at about half speed.
    # Fixing it makes every attachment faster at the same power - re-test all runs after.
    def move_attach(self, side, angle, speed=None, accel=None,power=50, wait_for=True):
        """Moves attachment. Use wait_for=False to move while driving."""
        orig_settings = self.drive_base.settings()
        # Max physical limits: (max_speed, max_accel, max_actuation)
        max_limits = self.drive_base.distance_control.limits()
        max_phys_speed = max_limits[0] 
        max_phys_accel = max_limits[1]
        # Determine settings for THIS move
        if power is not None:
            # Scaling power (1-100) to a high mm/s value
            move_speed = (power / 100) * max_phys_speed 
            move_accel = accel if accel is not None else min(2000, max_phys_accel) # High accel for 'snappy' power feel
        else:
            move_speed = speed if speed else orig_settings[0]
            move_accel = accel if accel else orig_settings[1]

        # AApply settings with Safety Clamping to prevent ValueError
        # We MUST pass integers or floats, and they MUST be within limits
        self.drive_base.settings(
            straight_speed=min(move_speed, max_phys_speed),
            straight_acceleration=min(move_accel, max_phys_accel),
            turn_rate=orig_settings[2],
            turn_acceleration=orig_settings[3]
        )

        motor = self.left_attach if side == "left" else self.right_attach
        if motor:
            motor.run_angle(move_speed, angle, wait=wait_for, then=Stop.HOLD)
        # Restore the original global settings
        self.drive_base.settings(*orig_settings)
        self.drive_base.use_gyro(True)

    # Gear slack per arm, in motor degrees - set in the season class (e.g. Bioglow)
    LEFT_HOME = 0
    RIGHT_HOME = 0

    def arm_to(self, side, target, power=50, wait_for=True):
        """
        Moves an attachment TO a fixed position (move_attach moves BY an amount,
        so a blocked move or a different hand-set start carried into every later move).
        Positions are measured from where the arm was when reset_angle(0) was called,
        plus LEFT_HOME / RIGHT_HOME.

        Examples:
            self.arm_to("left", 120, power=30)
            self.arm_to("right", -75, power=50, wait_for=False)
        """
        motor = self.left_attach if side == "left" else self.right_attach
        if not motor: return
        target = target + (self.LEFT_HOME if side == "left" else self.RIGHT_HOME)
        speed = power / 100 * self.drive_base.distance_control.limits()[0]   # same speed scale as move_attach
        motor.run_target(speed, target, then=Stop.HOLD, wait=wait_for)
        if wait_for:
            print("arm", side, "-> target", target, "| now at", motor.angle())

    def rotate_attach(self, side, rotations, speed=None, accel=None, power=50, wait_for=True):
        """Rotates attachment by number of rotations (e.g. 1.5 rotations)."""
        # Convert rotations to degrees (1 rotation = 360 degrees)
        angle_in_degrees = rotations * 360
        
        # Call your existing logic-heavy function with the calculated degrees
        self.move_attach(
            side=side, 
            angle=angle_in_degrees, 
            speed=speed, 
            accel=accel, 
            power=power, 
            wait_for=wait_for
        )