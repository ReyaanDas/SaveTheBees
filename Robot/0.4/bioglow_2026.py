from pybricks.parameters import Port, Color, Stop
from pybricks.tools import wait, StopWatch   # NEW: StopWatch for run timing
from robot import Robot

# =============================================================================
# 2026 BIO GLOW SETUP & MENU
# =============================================================================

# =============================================================================
# 1. TOP-LEVEL CONFIGURATION (Change these for the match)
# =============================================================================
WHEEL_DIAMETER = 62.4   # LEGO 32019 tire (was 56)
AXLE_TRACK = 150.2
MY_MISSIONS = [1, 2, 3, 4, 5, 6]  # Simply edit this list to add/remove runs
# Port Configuration
LEFT_DRIVE = Port.F
RIGHT_DRIVE = Port.B
LEFT_ATTACH = Port.E
RIGHT_ATTACH = Port.A
LEFT_LINE = Port.C
RIGHT_LINE = Port.D

class Bioglow(Robot):
    """Custom Robot class for 2026 BIO GLOW Challenge with specific missions."""

    # Arm settings for arm_to (in robot.py). Positions are measured from where
    # the arm was when Run 1 started.
    # Left arm gear slack: motor degrees between the bottom stop and where the arm
    # really starts lifting (measured 77 on 2026-11-06). Tune here if lifts end low/high.
    LEFT_HOME = 77
    # Right arm: no push at start (it holds the team model) - 0 = where you set it by hand
    RIGHT_HOME = 0

    def fast_drive(self, degrees, accel=1500):
        """Long drives: full power (100) + quicker start/stop (accel cap 800 -> 1500),
        then puts the limits back. If the robot slips at the start, lower accel (e.g. 1200).
        To revert one drive, replace it with the old line in its comment."""
        orig = self.drive_base.distance_control.limits()
        self.drive_base.distance_control.limits(acceleration=accel)
        self.drive(self.deg_to_mm(degrees), power=100, accel=accel, gyro=True)
        self.drive_base.distance_control.limits(*orig)

    def arm_safe(self, side, angle, power=75, max_ms=1000):
        """Like move_attach, but never gets stuck: goes on when the arm is done,
        stalled (blocked by an object), or after max_ms."""
        motor = self.left_attach if side == "left" else self.right_attach
        self.move_attach(side, angle, power=power, wait_for=False)
        for _ in range(max_ms // 10):   # check every 10 ms
            wait(10)
            if motor.done() or motor.stalled():
                break

    def left_to(self, target, power=50, wait_for=True):
        """NEW (ARM): move the left arm TO a position, measured from where it was at the
        start of the run (straight up = 0). A blocked/short move doesn't carry into later moves."""
        self.move_attach("left", target - self.left_attach.angle(), power=power, wait_for=wait_for)

    def left_safe_to(self, target, power=75, max_ms=1000):
        """NEW (ARM): like arm_safe, but moves the left arm TO a position (from the run's zero).
        Never gets stuck: goes on when done, stalled, or after max_ms."""
        self.arm_safe("left", target - self.left_attach.angle(), power=power, max_ms=max_ms)
        print("left_safe_to", target, "| now at", self.left_attach.angle())   # shows if the arm got blocked

    def save_defaults(self):
        """NEW: remember the good motor/drive settings at program start (see restore_defaults)."""
        self._def_settings = self.drive_base.settings()
        self._def_dlimits = self.drive_base.distance_control.limits()
        self._def_lim_l = self.left_motor.control.limits()
        self._def_lim_r = self.right_motor.control.limits()

    def restore_defaults(self):
        """NEW: put the settings back at the start of every run. A run stopped in the middle of a
        move (e.g. Run 2's wall push, which lowers torque to 40%) left the motors weak for every
        run after it, until the program restarted."""
        try:
            self.drive_base.stop()
            self.drive_base.settings(*self._def_settings)
            self.drive_base.distance_control.limits(*self._def_dlimits)
            self.left_motor.control.limits(*self._def_lim_l)
            self.right_motor.control.limits(*self._def_lim_r)
        except Exception as e:
            print("restore_defaults failed:", e)
        print("Run start: torque L/R", self.left_motor.control.limits()[2], self.right_motor.control.limits()[2],
              "| accel limit", self.drive_base.distance_control.limits()[1])

    def turn_sync(self, target, speed=45, accel=100):
        """NEW: gyro_turn_to + re-sync. After a turn the robot rolls on a few degrees; without
        a re-sync the next drive (gyro on OR off) uses the old heading and swings.
        Prints the heading so logs show where it varies."""
        self.gyro_turn_to(target, speed=speed, accel=accel)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        print("turn_sync", target, "| settled at", self.hub.imu.heading())

    def right_to(self, target, power=50, wait_for=True):
        """NEW (ARM): move the right arm TO a position, measured from where it was at the
        start of the run (= 0). A blocked/short move doesn't carry into later moves."""
        self.move_attach("right", target - self.right_attach.angle(), power=power, wait_for=wait_for)
        if wait_for:
            print("right_to", target, "| now at", self.right_attach.angle())   # shows if the arm got blocked

    def run_1_mission_1(self):
        self.left_attach.run_until_stalled(-400, then=Stop.HOLD, duty_limit=30)
        self.left_attach.reset_angle(0)
        self.right_attach.reset_angle(0)
        self.arm_to("left", 75, power=75, wait_for=False)
        self.drive(self.deg_to_mm(1020), power=90, gyro=True)
        self.turn_sync(-12)   # SYNC: was gyro_turn_to(-12, speed=45, accel=100)
        self.drive(self.deg_to_mm(160), power=50, gyro=True)   # GYRO: was gyro=False - twist 3.7-6 deg varied each run
        self.arm_to("left", 275, power=50)

    def run_1_mission_2(self):
        self.drive(self.deg_to_mm(90), power=50, gyro=True)
        self.turn_sync(30)   # SYNC: was gyro_turn_to(35, speed=45, accel=100)
        self.drive(self.deg_to_mm(180), power=60, gyro=True)
        self.arm_to("right", -100, power=30)
        self.arm_to("right", 0, power=50, wait_for=False)
        self.arm_to("left", 0, power=50, wait_for=False)

    def run_1_mission_3(self):
        self.drive(self.deg_to_mm(-160), power=80, gyro=True)
        self.turn_sync(-23)   # SYNC: was gyro_turn_to(-25, speed=45, accel=100)
        self.drive(self.deg_to_mm(-500), power=80, gyro=True)
        self.turn_sync(3)   # SYNC: was gyro_turn_to(3, speed=45, accel=100)
        self.drive(self.deg_to_mm(200), power=80, gyro=True)
        self.turn_sync(13)   # SYNC: was gyro_turn_to(13, speed=45, accel=100)
        self.arm_to("left", 120, power=30)
        self.drive(self.deg_to_mm(-135), power=80, gyro=True)   # GYRO: was gyro=False - robot twisted 4.6-6.4 deg here, so the next turn started from a different spot
        self.turn_sync(-17)   # was -12, -7 (10 deg more left than -7, after -135 drive went gyro=True). Before: -5 (1 deg less right). SYNC: was gyro_turn_to(-5, speed=45, accel=100)
        self.drive(self.deg_to_mm(-179), power=80, gyro=False)
        self.arm_to("left", 280, power=30, wait_for=False)
        self.turn_sync(-4)   # SYNC: was gyro_turn_to(0, speed=45, accel=100) (was -1: turns 2° less right)
        self.arm_to("right", -150, power=30)
        self.drive(self.deg_to_mm(130), power=50, gyro=False)
        self.arm_to("right", -100, power=20)
        self.turn_sync(26)   # SYNC: was gyro_turn_to(30, speed=45, accel=100)
        self.drive(self.deg_to_mm(-270), power=40, gyro=True)   # TODO(speed): try 40 if it still works
        self.arm_to("right", -255, power=20)
        self.drive(self.deg_to_mm(-120), power=80, gyro=True)
        self.arm_to("right", -75, power=50, wait_for=False)
        self.turn_sync(-15)   # SYNC: was gyro_turn_to(-15, speed=45, accel=100)
        self.drive(self.deg_to_mm(-538), power=90, gyro=False)

    def run_1(self):
        self.run_1_mission_1()
        self.run_1_mission_2()
        self.run_1_mission_3()
    
    # Runs 2 and 3 = the old Run 2 split in two. The kid puts the robot back at the
    # SAME start spot after Run 2, and Run 3 does the rest.
    def run_2(self):
        """City dock (Biocentric Architecture)."""
        self.left_attach.reset_angle(0)   # kids set the left arm straight UP = 0
        self.run2_done = True             # tells Run 3 to keep this arm zero
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)   # square on the wall (same as Run 2)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)
        self.turn_left(87, speed=100, accel=200, min_rate=20)   # FAST: was speed=50
        wait(50)
        self.drive(self.deg_to_mm(610), power=70, gyro=True)   # FAST: was power=50
        self.drive(self.deg_to_mm(-130), power=30, gyro=True)
        self.left_to(-150, power=30)
        self.drive(self.deg_to_mm(70), power=30, gyro=True)
        self.left_to(-300, power=30)
        self.drive(self.deg_to_mm(-110), power=30, accel=3000, gyro=True)
        self.drive(self.deg_to_mm(80), power=30, gyro=True)
        self.left_to(-100, power=80)
        # NEW: drive back home (was: stop here, kid picks it up). To revert, delete down to "END back home"
        # was: self.left_to(0, power=80, wait_for=False) here (arm up WHILE driving) - arm didn't get back to start
        self.left_to(0, power=80, wait_for=False)   # NEW: arm back UP while driving back. TUNE: if it ends past the start position, use e.g. -10
        self.drive(self.deg_to_mm(-520), power=80, gyro=True)   # FAST: back to where it turned (520 = 610-120+60-110+80)
        # NEW: make sure the arm finished before Run 2 ends (usually already done = no extra time; max 1 s)
        # was: self.left_safe_to(0, power=80) after the drive (waited ~0.5 s)
        for _ in range(100):
            if self.left_attach.done():
                break
            wait(10)
        print("Run 2 end: left arm at", self.left_attach.angle(), "(start = 0)")

    def run_3_mission_1(self):
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)   # square on the wall (same as Run 2)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)
        self.turn_left(52, speed=50)
        wait(50)   # SETTLE: tried wait(100) - more overshoot caught, less consistent; back to 50
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync drive base to the real heading (same fix as Run 2 M2). Delete to revert
        self.drive(self.deg_to_mm(800), power=60, gyro=True)   # TUNE: just past the white home edge (Run 2 is here after the City dock)
        self.move_attach("right", 110, power=30)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync after the arm push. Delete to revert
        self.drive(self.deg_to_mm(-370), power=60, gyro=True)
        self.turn_right(43, speed=100, accel=200)
        wait(50)   # SETTLE: tried wait(100) - more overshoot caught, less consistent; back to 50
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync after the turn. Delete to revert
        self.drive(self.deg_to_mm(460), power=50, gyro=True)
        self.left_to(-190, power=30)   # ARM: was move_attach("left", -100, power=30)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(-180), power=60, gyro=True)

    def run_3_mission_2(self):
        self.turn_right(20, speed=100, accel=200)   # was 20 - keeps the same 18 heading now that the turn before is -1 (was -2)
        wait(50)   # SETTLE: tried wait(100) - more overshoot caught, less consistent; back to 50
        self.left_to(0, power=80, wait_for=False)   # ARM: was move_attach("left", 200, power=80, wait_for=False)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(620), power=70, gyro=True)
        self.turn_left(80, speed=100, accel=200)
        wait(50)   # SETTLE: tried wait(100) - more overshoot caught, less consistent; back to 50
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(740), power=70, gyro=True)
        self.turn_left(55, speed=100, accel=200)
        wait(50)   # SETTLE: tried wait(100) - more overshoot caught, less consistent; back to 50
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(-340), power=30, gyro=True)
        self.drive(self.deg_to_mm(60), power=80, gyro=True)

    def run_3_mission_3(self):
        self.turn_right(35, speed=100, accel=200)
        wait(50)   # NEW: settle before re-sync
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(1000), power=70, gyro=True)
        self.turn_left(15, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(580), power=70, gyro=True)
        self.turn_right(43, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.drive(self.deg_to_mm(480), power=70, gyro=True)
        self.left_to(-280, power=20)   # ARM: was move_attach("left", -280, power=20)
        wait(500)
        self.left_to(-230, power=20)   # NEW: first 30 deg up slowly. To revert, delete this line
        self.left_to(0, power=80)   # ARM: was move_attach("left", 280, power=80)
        self.drive(self.deg_to_mm(-100), power=70, gyro=True)
        self.turn_right(75, speed=100, accel=200)
        wait(50)   # NEW: settle before re-sync
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())   # NEW: re-sync. Delete to revert
        self.fast_drive(-1400)   # FAST: was self.drive(self.deg_to_mm(1300), power=90, gyro=True)

    def run_3(self):
        if not getattr(self, "run2_done", False):
            self.left_attach.reset_angle(0)
            print("Run 3 start: no Run 2 yet - left arm zeroed here (set it straight UP)")
        print("Run 3 start: left arm at", self.left_attach.angle(), "(Run 2 ended at 0 = up)")   # shows if the kid moved it
        self.run_3_mission_1()
        self.run_3_mission_2()
        self.run_3_mission_3()
 
    def run_4_mission_1(self):
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)   # gyro OFF so the wall can straighten the robot. NEW: was -20, power=60 - too short to square a crooked placement
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.left_attach.reset_angle(0)   # ARM: left arm start position (set by hand) = 0. All Run 3 left moves go TO a position from here
        self.drive(self.deg_to_mm(760), power=80, gyro=True)  # no stop - roll into the slow part
        self.turn_to(0)   # undo any twist from hitting the model before coming back
        self.drive(self.deg_to_mm(-583), power=80, accel=1200, gyro=True)

    def run_4_mission_2(self):
        self.gyro_turn(90, speed=100, accel=250)   # 90° right of where it is now
        self.left_to(140, power=75, wait_for=False)   # ARM: was move_attach("left", 140, power=75, wait_for=False)
        self.drive(self.deg_to_mm(320), power=60, gyro=True)
        self.gyro_turn(-46, speed=80)
        self.drive(self.deg_to_mm(790), power=60, gyro=True)
        self.arm_safe("right", -100, power=75, max_ms=1000)   # SAFE: was move_attach("right", -100, power=75) - hung when the arm got blocked
        self.fast_drive(-400)   # FAST: was self.drive(self.deg_to_mm(-300), power=90, accel=4000, gyro=True)
        self.gyro_turn(15, speed=100, accel=250)
        self.fast_drive(-800)   # FAST: was self.drive(self.deg_to_mm(-800), power=90, accel=4000, gyro=True)

    def run_4_mission_3(self):
        self.gyro_turn(29, speed=100, accel=250)   # 40° right of where it is now
        self.drive(self.deg_to_mm(1760), power=80, accel=800, gyro=True)
        self.drive(self.deg_to_mm(-160), power=90, gyro=True)#increase to 180 if its a problem
        self.left_safe_to(-60, power=75)   # ARM: was arm_safe("left", -200, power=75). SAFE: was self.move_attach("left", -200, power=75)
        self.left_to(-20, power=75)        # ARM: was move_attach("left", 40, power=75)
        self.left_safe_to(-100, power=75)  # ARM: was arm_safe("left", -80, power=75). SAFE: was self.move_attach("left", -80, power=75)
        self.left_to(60, power=100)        # ARM: was move_attach("left", 120, power=100)
        self.fast_drive(-1300)   # FAST: was self.drive(self.deg_to_mm(-1300), power=90, gyro=True)

    def run_4(self):
        self.run_4_mission_1()
        self.run_4_mission_2()
        self.run_4_mission_3()       
 
    def run_5_mission_1(self):
        # Zero the gyro here (turns below use exact headings): the reset at run start
        # doesn't zero it if the previous run ended with a gyro=False drive
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)   # gyro OFF so the wall can straighten the robot. NEW: was -20, power=60 - too short to square a crooked placement
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.right_attach.reset_angle(0)   # ARM: right arm start position (set by hand) = 0. All Run 4 right moves go TO a position from here
        self.left_attach.reset_angle(0)    # ARM: same for the left arm
        self.right_to(-240, power=75, wait_for=False)   # ARM: was move_attach("right", -240, power=75, wait_for=False)
        self.left_to(140, power=50, wait_for=False)   # starts, doesn't wait. ARM: was move_attach("left", 140, power=50, wait_for=False)
        self.drive(self.deg_to_mm(1310), power=90, gyro=True)#change speed to 80 if it does not work.
        self.right_to(10, power=75)   # ARM: was move_attach("right", 250, power=75)

    def run_5_mission_2(self):
        self.gyro_turn(-35, speed=30)
        self.drive(self.deg_to_mm(-72), power=50, gyro=True)
        self.left_to(0, power=30)     # ARM: was move_attach("left", -140, power=30)
        self.drive(self.deg_to_mm(140), power=20, gyro=True)
        self.left_to(180, power=40)   # ARM: was move_attach("left", 180, power=40)
        self.drive(self.deg_to_mm(-251), power=80, gyro=True)

    def run_5_mission_3(self):
        self.gyro_turn_to(94, speed=80, accel=150)
        self.drive(self.deg_to_mm(521), power=80, gyro=True)
        self.right_to(-200, power=75, wait_for=True)   # ARM: was move_attach("right", -200, power=75, wait_for=False)
        self.gyro_turn_to(-4, speed=80, accel=250)
        self.drive(self.deg_to_mm(220), power=40, gyro=True)
        self.right_to(-100, power=75)   # ARM: was move_attach("right", 100, power=75)
        self.drive(self.deg_to_mm(-180), power=50, gyro=True)
        self.push(self.deg_to_mm(1300), power=100, timeout=5000)   # full raw power for the heavy piece, gyro-steered
        # NEW: shake - back a little, push again, twice. To revert, delete this comment + the 3 loop lines
        for _ in range(2):
            self.drive(self.deg_to_mm(-30), power=60, gyro=True)
            self.push(self.deg_to_mm(20), power=100, timeout=800)
        self.drive(self.deg_to_mm(-260), power=50, gyro=True)
        self.right_to(100, power=75, wait_for=True)   # ARM: was move_attach("right", 200, power=75, wait_for=False)
        self.gyro_turn_to(-140, speed=150, accel=400)
        self.fast_drive(1256)

    def run_5(self):
        self.run_5_mission_1()
        self.run_5_mission_2()
        self.run_5_mission_3()
        
    def run_6_mission_1(self):
        self.fast_drive(1000)
        self.gyro_turn(90, speed=100, accel=250)
        self.drive(self.deg_to_mm(808), power=80, gyro=True)
        wait(100)
        self.drive(self.deg_to_mm(269), power=30, gyro=True)
        self.move_attach("right", -100, power=90)
        wait(100)
        self.move_attach("right", 100, power=30)
        self.move_attach("right", -100, power=30)
        self.move_attach("right", 100, power=30)
        self.fast_drive(-800)

    def run_6(self):
        self.run_6_mission_1()

    def run_mission(self, mission_id):
        """Execution logic for each mission."""
        # NEW: time the whole run (includes the 0.2 s reset)
        self.run_timer = StopWatch()
        # 1. High-speed pre-mission calibration
        self.restore_defaults()   # NEW: undo settings left behind by a stopped run. Delete to revert
        self.drive_base.use_gyro(True)   # NEW: so reset() zeroes the GYRO even if the last run ended with gyro=False (bad Run 1s started at 12.7 / 22.5 deg). Delete to revert
        self.reset(0) 
        
        # 2. Select and start the run
        if mission_id == 1:
            self.run_1()
        elif mission_id == 2: 
            self.run_2()
        elif mission_id == 3:
            self.run_3()
        elif mission_id == 4:
            self.run_4()
        elif mission_id == 5:
            self.run_5()
        elif mission_id == 6:
            self.run_6()

        # 3. Release the drive motors so they stop holding heading/position after the run
        self.drive_base.stop()
        print("RUN", mission_id, "TIME:", round(self.run_timer.time() / 1000, 1), "s")   # NEW: run time

        # 4. Success signal
        self.hub.light.on(Color.GREEN)
        wait(100)

bot = Bioglow(LEFT_DRIVE, RIGHT_DRIVE, LEFT_ATTACH, RIGHT_ATTACH, LEFT_LINE, RIGHT_LINE, WHEEL_DIAMETER, AXLE_TRACK)

bot.save_defaults()   # NEW: remember the good settings before any run changes them

# NEW: cap the drive motors at the voltage we tuned with (~7.8 V), so a fully charged battery
# (8.3 V) doesn't make drives/turns/pushes stronger. Below 7.8 V it has no effect.
# To revert, delete these lines down to "END voltage cap".
MAX_DRIVE_MV = 7800
try:
    bot.left_motor.settings(max_voltage=MAX_DRIVE_MV)
    bot.right_motor.settings(max_voltage=MAX_DRIVE_MV)
    print("Drive motor voltage cap:", bot.left_motor.settings(), "mV")
except Exception as e:
    print("Voltage cap not supported by this firmware:", e)
# END voltage cap

# Sensors aren't used in any run - switch their lights off (they turn back on if a run reads them)
if bot.line_l: bot.line_l.lights.off()
if bot.line_r: bot.line_r.lights.off()

# Print current (default) settings: 
# (straight_speed, straight_accel, turn_rate, turn_accel)
print("Default Settings:", bot.drive_base.settings())

# Print maximum physical limits the motor can reach
# TODO(speed): accel limit 800 caps every drive start/stop (accel > 800 has no effect). Raising it, e.g. distance_control.limits(acceleration=1500), speeds up all drives - watch for wheel slip
print("Physical Limits:", bot.drive_base.distance_control.limits())

# --- START THE PROGRAM ---
bot.main_menu(MY_MISSIONS)