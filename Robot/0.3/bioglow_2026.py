from pybricks.parameters import Port, Color, Stop
from pybricks.tools import wait, StopWatch
from umath import pi
from robot import Robot


WHEEL_DIAMETER = 62.4
AXLE_TRACK = 150.2
MY_MISSIONS = [1, 2, 3, 4, 5, 6, 7]
LEFT_DRIVE = Port.F
RIGHT_DRIVE = Port.B
LEFT_ATTACH = Port.E
RIGHT_ATTACH = Port.A
LEFT_LINE = Port.C
RIGHT_LINE = Port.D

class Bioglow(Robot):

    LEFT_HOME = 77
    RIGHT_HOME = 0

    def fast_drive(self, degrees, accel=1500):
        orig = self.drive_base.distance_control.limits()
        self.drive_base.distance_control.limits(acceleration=accel)
        self.drive(self.deg_to_mm(degrees), power=100, accel=accel, gyro=True)
        self.drive_base.distance_control.limits(*orig)

    def arm_safe(self, side, angle, power=75, max_ms=1000):
        motor = self.left_attach if side == "left" else self.right_attach
        self.move_attach(side, angle, power=power, wait_for=False)
        for _ in range(max_ms // 10):
            wait(10)
            if motor.done() or motor.stalled():
                break

    def back_until_white(self, speed=100, threshold=70, max_mm=400, heading=None):
        if heading is None:
            heading = self.hub.imu.heading()
        self.drive_base.stop()
        mm_per_wheel_deg = pi * self.wheel_dia / 360
        wheel_speed = speed / mm_per_wheel_deg
        l0 = self.left_motor.angle()
        r0 = self.right_motor.angle()
        hits = 0
        went = 0
        while went < max_mm:
            err = heading - self.hub.imu.heading()
            corr = 10 * err
            self.left_motor.run(-wheel_speed + corr)
            self.right_motor.run(-wheel_speed - corr)
            l = self.line_l.reflection()
            r = self.line_r.reflection()
            went = abs((self.left_motor.angle() - l0) + (self.right_motor.angle() - r0)) / 2 * mm_per_wheel_deg
            hits = hits + 1 if (l > threshold and r > threshold) else 0
            if hits >= 3:
                break
            wait(5)
        self.left_motor.brake()
        self.right_motor.brake()
        self.drive_base.use_gyro(True)
        print("back_until_white: went", int(went), "mm, found:", hits >= 3,
              "L/R:", self.line_l.reflection(), self.line_r.reflection(), "heading:", self.hub.imu.heading())

    def left_to(self, target, power=50, wait_for=True):
        self.move_attach("left", target - self.left_attach.angle(), power=power, wait_for=wait_for)

    def left_safe_to(self, target, power=75, max_ms=1000):
        self.arm_safe("left", target - self.left_attach.angle(), power=power, max_ms=max_ms)
        print("left_safe_to", target, "| now at", self.left_attach.angle())

    def save_defaults(self):
        self._def_settings = self.drive_base.settings()
        self._def_dlimits = self.drive_base.distance_control.limits()
        self._def_lim_l = self.left_motor.control.limits()
        self._def_lim_r = self.right_motor.control.limits()

    def restore_defaults(self):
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
        self.gyro_turn_to(target, speed=speed, accel=accel)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        print("turn_sync", target, "| settled at", self.hub.imu.heading())

    def right_to(self, target, power=50, wait_for=True):
        self.move_attach("right", target - self.right_attach.angle(), power=power, wait_for=wait_for)
        if wait_for:
            print("right_to", target, "| now at", self.right_attach.angle())

    def run_1_mission_1(self):
        self.left_attach.run_until_stalled(-400, then=Stop.HOLD, duty_limit=30)
        self.left_attach.reset_angle(0)
        self.right_attach.reset_angle(0)
        self.arm_to("left", 75, power=75, wait_for=False)
        self.drive(self.deg_to_mm(1020), power=90, gyro=True)
        self.turn_sync(-12)
        self.drive(self.deg_to_mm(160), power=50, gyro=True)
        self.arm_to("left", 275, power=50)

    def run_1_mission_2(self):
        self.drive(self.deg_to_mm(90), power=50, gyro=True)
        self.turn_sync(30)
        self.drive(self.deg_to_mm(180), power=60, gyro=True)
        self.arm_to("right", -100, power=30)
        self.arm_to("right", 0, power=50, wait_for=False)
        self.arm_to("left", 0, power=50, wait_for=False)

    def run_1_mission_3(self):
        self.drive(self.deg_to_mm(-160), power=80, gyro=True)
        self.turn_sync(-23)
        self.drive(self.deg_to_mm(-500), power=80, gyro=True)
        self.turn_sync(3)
        self.drive(self.deg_to_mm(200), power=80, gyro=True)
        self.turn_sync(13)
        self.arm_to("left", 120, power=30)
        self.drive(self.deg_to_mm(-135), power=80, gyro=True)
        self.turn_sync(-17)
        self.drive(self.deg_to_mm(-179), power=80, gyro=False)
        self.arm_to("left", 280, power=30, wait_for=False)
        self.turn_sync(-4)
        self.arm_to("right", -150, power=30)
        self.drive(self.deg_to_mm(130), power=50, gyro=False)
        self.arm_to("right", -100, power=20)
        self.turn_sync(26)
        self.drive(self.deg_to_mm(-270), power=40, gyro=True)
        self.arm_to("right", -255, power=20)
        self.drive(self.deg_to_mm(-120), power=80, gyro=True)
        self.arm_to("right", -75, power=50, wait_for=False)
        self.turn_sync(-15)
        self.drive(self.deg_to_mm(-538), power=90, gyro=False)

    def run_1(self):
        self.run_1_mission_1()
        self.run_1_mission_2()
        self.run_1_mission_3()

    def run_1_1(self):
        self.move_attach("right", -240, power=75, wait_for=False)
        self.drive(self.deg_to_mm(1360), power=90, gyro=True)
        self.move_attach("right", 160, power=75)
        wait(500)
      

    def run_2_mission_1(self):
        self.left_attach.reset_angle(0)
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)
        self.turn_left(87, speed=50)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(610), power=50, gyro=True)
        self.drive(self.deg_to_mm(-130), power=30, gyro=True)
        self.left_to(-160, power=30)
        self.drive(self.deg_to_mm(70), power=30, gyro=True)
        self.left_to(-300, power=30)
        self.drive(self.deg_to_mm(-110), power=30, accel=3000, gyro=True)
        self.drive(self.deg_to_mm(80), power=30, gyro=True)
        self.left_to(-100, power=80)
        self.drive(self.deg_to_mm(-100), power=50, gyro=True)
        self.gyro_turn_to(-87, speed=45, accel=100, min_rate=20)
        self.back_until_white(speed=100, threshold=60, heading=-87)
        self.gyro_turn_to(0, speed=100, accel=200)
        self.drive(self.deg_to_mm(-150), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.wall_dev = self.hub.imu.heading()
        if abs(self.wall_dev) <= 3:
            self.wall_dev = 0
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)

    def run_2_mission_2(self):
        self.turn_left(38 + self.wall_dev, speed=100, accel=200, min_rate=20)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(647), power=60, gyro=True)
        self.gyro_turn_to(-41.5 - self.wall_dev, speed=45, accel=100, min_rate=20)
        self.move_attach("right", 110, power=30)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-450), power=60, gyro=True)
        self.gyro_turn_to(-1 - self.wall_dev, speed=100, accel=200, min_rate=20)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(490), power=50, gyro=True)
        self.left_to(-200, power=30)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-100), power=60, gyro=True)

    def run_2_mission_3(self):
        self.turn_right(19, speed=100, accel=200)
        self.left_to(0, power=80, wait_for=False)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(620), power=70, gyro=True)
        self.turn_left(90, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(690), power=70, gyro=True)
        self.turn_left(65, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-300), power=30, gyro=True)
        self.drive(self.deg_to_mm(60), power=80, gyro=True)

    def run_2_mission_4(self):
        self.turn_right(47, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(1000), power=70, gyro=True)
        self.turn_left(15, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(510), power=70, gyro=True)
        self.turn_right(35, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(560), power=70, gyro=True)
        self.left_to(-280, power=20)
        wait(500)
        self.left_to(0, power=80)
        self.drive(self.deg_to_mm(-100), power=70, gyro=True)
        self.turn_right(90, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.fast_drive(-1400)

    def split(self, label):
        print("TIME", label, round(self.run_timer.time() / 1000, 1), "s")

    def run_2(self):
        self.run_2_mission_1()
        self.split("after M1 (City dock + squaring)")
        self.run_2_mission_2()
        self.split("after M2 (Window to the Past)")
        self.run_2_mission_3()
        self.split("after M3")
        self.run_2_mission_4()
    
    def run_3_mission_1(self):
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.left_attach.reset_angle(0)
        self.drive(self.deg_to_mm(760), power=80, gyro=True)
        self.turn_to(0)
        self.drive(self.deg_to_mm(-583), power=80, accel=1200, gyro=True)

    def run_3_mission_2(self):
        self.gyro_turn(90, speed=100, accel=250)
        self.left_to(140, power=75, wait_for=False)
        self.drive(self.deg_to_mm(300), power=60, gyro=True)
        self.gyro_turn(-46, speed=80)
        self.drive(self.deg_to_mm(790), power=60, gyro=True)
        self.move_attach("right", -100, power=75)
        self.fast_drive(-400)
        self.gyro_turn(15, speed=100, accel=250)
        self.fast_drive(-700)

    def run_3_mission_3(self):
        self.gyro_turn(30, speed=100, accel=250)
        self.drive(self.deg_to_mm(1700), power=80, accel=800, gyro=True)
        self.drive(self.deg_to_mm(-160), power=90, gyro=True)
        self.left_safe_to(-60, power=75)
        self.left_to(-20, power=75)
        self.left_safe_to(-100, power=75)
        self.left_to(60, power=100)
        self.fast_drive(-1300)

    def run_3(self):
        self.run_3_mission_1()
        self.run_3_mission_2()
        self.run_3_mission_3()       
 
    def run_4_mission_1(self):
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.right_attach.reset_angle(0)
        self.left_attach.reset_angle(0)
        self.right_to(-240, power=75, wait_for=False)
        self.left_to(140, power=50, wait_for=False)
        self.drive(self.deg_to_mm(1310), power=90, gyro=True)
        self.right_to(10, power=75)

    def run_4_mission_2(self):
        self.gyro_turn(-35, speed=30)
        self.drive(self.deg_to_mm(-72), power=50, gyro=True)
        self.left_to(0, power=30)
        self.drive(self.deg_to_mm(160), power=20, gyro=True)
        self.left_to(180, power=40)
        self.drive(self.deg_to_mm(-251), power=80, gyro=True)

    def run_4_mission_3(self):
        self.gyro_turn_to(94, speed=80, accel=150)
        self.drive(self.deg_to_mm(521), power=80, gyro=True)
        self.right_to(-200, power=75, wait_for=False)
        self.gyro_turn_to(-4, speed=80, accel=250)
        self.drive(self.deg_to_mm(220), power=40, gyro=True)
        self.right_to(-100, power=75)
        self.drive(self.deg_to_mm(-180), power=50, gyro=True)
        self.push(self.deg_to_mm(1300), power=100, timeout=5000)
        for _ in range(2):
            self.drive(self.deg_to_mm(-30), power=60, gyro=True)
            self.push(self.deg_to_mm(20), power=100, timeout=800)
        self.drive(self.deg_to_mm(-280), power=50, gyro=True)
        self.gyro_turn_to(-140, speed=150, accel=400)
        self.right_to(60, power=75, wait_for=False)
        self.fast_drive(1256)

    def run_4(self):
        self.run_4_mission_1()
        self.run_4_mission_2()
        self.run_4_mission_3()
        
    def run_5_mission_1(self):
        self.fast_drive(1000)
        self.gyro_turn(88, speed=100, accel=250)
        self.drive(self.deg_to_mm(808), power=80, gyro=True)
        wait(100)
        self.drive(self.deg_to_mm(269), power=30, gyro=True)
        self.move_attach("right", -100, power=90)
        wait(100)
        self.move_attach("right", 100, power=30)
        self.move_attach("right", -100, power=30)
        self.move_attach("right", 100, power=30)
        self.fast_drive(-800)

    def run_5(self):
        self.run_5_mission_1()

    def run_6(self):
        self.left_attach.reset_angle(0)
        self.run6_done = True
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)
        self.turn_left(87, speed=100, accel=200, min_rate=20)
        wait(50)
        self.drive(self.deg_to_mm(610), power=70, gyro=True)
        self.drive(self.deg_to_mm(-130), power=30, gyro=True)
        self.left_to(-150, power=30)
        self.drive(self.deg_to_mm(70), power=30, gyro=True)
        self.left_to(-300, power=30)
        self.drive(self.deg_to_mm(-110), power=30, accel=3000, gyro=True)
        self.drive(self.deg_to_mm(80), power=30, gyro=True)
        self.left_to(-100, power=80)
        self.left_to(0, power=80, wait_for=False)
        self.drive(self.deg_to_mm(-520), power=80, gyro=True)
        for _ in range(100):
            if self.left_attach.done():
                break
            wait(10)
        print("Run 6 end: left arm at", self.left_attach.angle(), "(start = 0)")

    def run_7_mission_1(self):
        self.drive(self.deg_to_mm(-60), power=40, gyro=False, stall=True, timeout=600)
        wait(100)
        self.drive_base.use_gyro(True)
        self.drive_base.reset(0, 0)
        self.drive(self.deg_to_mm(50), power=40, gyro=True)
        self.turn_left(52, speed=50)
        wait(50)
        print("R7 after turn:", self.hub.imu.heading(), "(target -52)")
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(800), power=60, gyro=True)
        print("R7 after 780 drive:", self.hub.imu.heading())
        self.move_attach("right", 110, power=30)
        print("R7 after right arm:", self.hub.imu.heading())
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-370), power=60, gyro=True)
        print("R7 after -350 drive:", self.hub.imu.heading())
        self.turn_right(43, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(460), power=50, gyro=True)
        print("R7 after 460 drive:", self.hub.imu.heading())
        self.left_to(-190, power=30)
        print("R7 after left arm:", self.hub.imu.heading())
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-180), power=60, gyro=True)

    def run_7_mission_2(self):
        self.turn_right(20, speed=100, accel=200)
        wait(50)
        self.left_to(0, power=80, wait_for=False)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(620), power=70, gyro=True)
        print("R7M2 after 620:", self.hub.imu.heading())
        self.turn_left(80, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(760), power=70, gyro=True)
        print("R7M2 after 680:", self.hub.imu.heading())
        self.turn_left(55, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(-340), power=30, gyro=True)
        print("R7M2 after -340:", self.hub.imu.heading())
        self.drive(self.deg_to_mm(60), power=80, gyro=True)

    def run_7_mission_3(self):
        self.turn_right(35, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(1000), power=70, gyro=True)
        self.turn_left(15, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(580), power=70, gyro=True)
        self.turn_right(40, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.drive(self.deg_to_mm(480), power=70, gyro=True)
        self.left_to(-280, power=20)
        wait(500)
        self.left_to(-230, power=20)
        self.left_to(0, power=80)
        self.drive(self.deg_to_mm(-100), power=70, gyro=True)
        self.turn_right(75, speed=100, accel=200)
        wait(50)
        self.drive_base.reset(self.drive_base.distance(), self.hub.imu.heading())
        self.fast_drive(-1400)

    def run_7(self):
        if not getattr(self, "run6_done", False):
            self.left_attach.reset_angle(0)
            print("Run 7 start: no Run 6 yet - left arm zeroed here (set it straight UP)")
        print("Run 7 start: left arm at", self.left_attach.angle(), "(Run 6 ended at 0 = up)")
        self.run_7_mission_1()
        self.run_7_mission_2()
        self.run_7_mission_3()
 
    def run_mission(self, mission_id):
        self.run_timer = StopWatch()
        self.restore_defaults()
        self.drive_base.use_gyro(True)
        self.reset(0) 
        
        if mission_id == 1:
            self.run_1()
        elif mission_id == 2: 
            self.run_6()
        elif mission_id == 3:
            self.run_7()
        elif mission_id == 4:
            self.run_3()
        elif mission_id == 5:
            self.run_4()
        elif mission_id == 6:
            self.run_5()
        elif mission_id == 7:
            self.run_2()

        self.drive_base.stop()
        print("RUN", mission_id, "TIME:", round(self.run_timer.time() / 1000, 1), "s")

        self.hub.light.on(Color.GREEN)
        wait(100)

bot = Bioglow(LEFT_DRIVE, RIGHT_DRIVE, LEFT_ATTACH, RIGHT_ATTACH, LEFT_LINE, RIGHT_LINE, WHEEL_DIAMETER, AXLE_TRACK)

bot.save_defaults()

MAX_DRIVE_MV = 7800
try:
    bot.left_motor.settings(max_voltage=MAX_DRIVE_MV)
    bot.right_motor.settings(max_voltage=MAX_DRIVE_MV)
    print("Drive motor voltage cap:", bot.left_motor.settings(), "mV")
except Exception as e:
    print("Voltage cap not supported by this firmware:", e)

if bot.line_l: bot.line_l.lights.off()
if bot.line_r: bot.line_r.lights.off()

print("Default Settings:", bot.drive_base.settings())

print("Physical Limits:", bot.drive_base.distance_control.limits())

bot.main_menu(MY_MISSIONS)