import threading
import time

from robomaster import robot

from src.PID import PIDController
from src.logger import Logger
from src.sharp import sharp_sensor


# ระยะในส่วนควบคุมใช้หน่วยเซนติเมตร
TARGET_RIGHT_DISTANCE_CM = 10.0
FRONT_STOP_DISTANCE_CM = 5.0

# อ้างอิงการต่อเซนเซอร์จาก src/angle_configure.py
RIGHT_FRONT_BOARD = 3
RIGHT_FRONT_PORT = 1
RIGHT_BACK_BOARD = 3
RIGHT_BACK_PORT = 2

FORWARD_SPEED_MPS = 0.20
MAX_SIDE_SPEED_MPS = 0.15
N_A_RIGHT_SPEED_MPS = 0.10
# ทิศแกน y ของหุ่นยนต์จริงตรงข้ามกับเครื่องหมายจากตัวควบคุม
SIDE_DIRECTION = -1.0
MAX_YAW_SPEED_DPS = 30.0
MIN_YAW_SPEED_DPS = 10.0
# ทิศการหมุนของหุ่นยนต์จริงตรงข้ามกับเครื่องหมายจากตัวควบคุม
YAW_DIRECTION = -1.0
CONTROL_FREQUENCY_HZ = 20
TOF_FREQUENCY_HZ = 20
TOF_START_TIMEOUT_S = 3.0
TOF_STALE_TIMEOUT_S = 1.0
RIGHT_SENSOR_LOST_TIMEOUT_S = 1.0

# ลดการสั่นจาก noise ของ Sharp IR เมื่อค่าใกล้เป้าหมายแล้ว
DISTANCE_TOLERANCE_CM = 0.5
PARALLEL_TOLERANCE_CM = 0.3


class FrontToF:
    """เก็บค่า ToF ด้านหน้าล่าสุด ซึ่ง RoboMaster SDK ส่งมาเป็นมิลลิเมตร"""

    def __init__(self):
        self._distance_cm = None
        self._last_update = None
        self._lock = threading.Lock()
        self.ready = threading.Event()

    def update(self, distances):
        if not distances:
            return

        with self._lock:
            self._distance_cm = distances[0] / 10.0
            self._last_update = time.monotonic()
            self.ready.set()

    def read(self):
        with self._lock:
            return self._distance_cm, self._last_update


def read_right_wall(right_sensor):
    """คืนค่า (ขวาหน้า, ขวาหลัง) จาก Sharp IR เป็นเซนติเมตร"""
    right_front_cm = right_sensor.get_distance(
        RIGHT_FRONT_BOARD, RIGHT_FRONT_PORT
    )
    right_back_cm = right_sensor.get_distance(
        RIGHT_BACK_BOARD, RIGHT_BACK_PORT
    )
    return right_front_cm, right_back_cm


def follow_right_wall(ep_robot, right_sensor):
    """เดินตรงตามกำแพงขวาที่ 10 ซม. และหยุดเมื่อ ToF หน้าไม่เกิน 5 ซม."""
    chassis = ep_robot.chassis
    tof_sensor = ep_robot.sensor
    front_tof = FrontToF()

    # คุมระยะด้วยการเลื่อนซ้าย/ขวาของล้อ mecanum
    distance_pid = PIDController(
        kp=0.025,
        ki=0.0,
        kd=0.0,
        min_output=-MAX_SIDE_SPEED_MPS,
        max_output=MAX_SIDE_SPEED_MPS,
    )

    # คุม rf - rb ให้เป็นศูนย์ เพื่อให้ตัวหุ่นยนต์ขนานกับกำแพง
    parallel_pid = PIDController(
        kp=5.0,
        ki=0.0,
        kd=0.0,
        min_output=-MAX_YAW_SPEED_DPS,
        max_output=MAX_YAW_SPEED_DPS,
    )

    subscribed = False
    right_sensor_last_seen = time.monotonic()

    try:
        tof_sensor.sub_distance(freq=TOF_FREQUENCY_HZ, callback=front_tof.update)
        subscribed = True

        # ไม่ขยับจนกว่าจะได้รับข้อมูล ToF ครั้งแรก
        if not front_tof.ready.wait(TOF_START_TIMEOUT_S):
            raise RuntimeError("ไม่ได้รับข้อมูลจาก ToF ด้านหน้า")

        period = 1.0 / CONTROL_FREQUENCY_HZ
        previous_time = time.monotonic()

        print("[Main] Following right wall at 10 cm...")
        while True:
            loop_started = time.monotonic()
            front_cm, tof_updated_at = front_tof.read()

            # หยุดแบบ fail-safe ถ้า ToF ไม่ส่งค่ามา เพราะจะไม่รู้ว่าด้านหน้าปลอดภัยหรือไม่
            if (
                tof_updated_at is None
                or loop_started - tof_updated_at > TOF_STALE_TIMEOUT_S
            ):
                raise RuntimeError("ข้อมูล ToF ด้านหน้าขาดหายเกิน 1 วินาที")

            if front_cm <= FRONT_STOP_DISTANCE_CM:
                print(f"\n[Main] Front obstacle at {front_cm:.1f} cm. Stopping.")
                break

            right_front_cm, right_back_cm = read_right_wall(right_sensor)

            now = time.monotonic()
            dt = max(now - previous_time, 0.001)
            previous_time = now

            valid_distances = [
                distance
                for distance in (right_front_cm, right_back_cm)
                if distance is not None
            ]

            if valid_distances:
                right_sensor_last_seen = now
                average_right_cm = sum(valid_distances) / len(valid_distances)

                distance_error = TARGET_RIGHT_DISTANCE_CM - average_right_cm
                if abs(distance_error) <= DISTANCE_TOLERANCE_CM:
                    side_speed = 0.0
                    distance_pid.reset()
                else:
                    side_speed = distance_pid.compute(
                        TARGET_RIGHT_DISTANCE_CM, average_right_cm, dt
                    )
            else:
                average_right_cm = None
                side_speed = -N_A_RIGHT_SPEED_MPS
                distance_pid.reset()

            if right_front_cm is not None and right_back_cm is not None:
                parallel_error = right_front_cm - right_back_cm
                if abs(parallel_error) <= PARALLEL_TOLERANCE_CM:
                    yaw_speed = 0.0
                    parallel_pid.reset()
                else:
                    yaw_speed = parallel_pid.compute(0.0, parallel_error, dt)

                    # ค่าน้อยเกินไปอาจเอาชนะแรงเสียดทานของล้อจริงไม่ได้
                    if 0.0 < abs(yaw_speed) < MIN_YAW_SPEED_DPS:
                        yaw_speed = (
                            MIN_YAW_SPEED_DPS
                            if yaw_speed > 0.0
                            else -MIN_YAW_SPEED_DPS
                        )
            else:
                # ถ้า Sharp ตัวใดตัวหนึ่งเป็น N/A ให้เลื่อนขวาโดยไม่หมุน
                parallel_error = None
                yaw_speed = 0.0
                side_speed = -N_A_RIGHT_SPEED_MPS
                parallel_pid.reset()

            # กลับเครื่องหมายให้ตรงกับทิศหมุนของ chassis ที่ทดสอบบนหุ่นยนต์จริง
            if yaw_speed != 0.0:
                yaw_speed *= YAW_DIRECTION

            # กลับเครื่องหมายให้ทิศซ้าย/ขวาตรงกับ chassis ตัวจริง
            if side_speed != 0.0:
                side_speed *= SIDE_DIRECTION

            if (
                not valid_distances
                and now - right_sensor_last_seen > RIGHT_SENSOR_LOST_TIMEOUT_S
            ):
                raise RuntimeError("Sharp IR ด้านขวาอยู่นอกช่วงวัดเกิน 1 วินาที")

            chassis.drive_speed(
                x=FORWARD_SPEED_MPS,
                y=side_speed,
                z=yaw_speed,
                timeout=0.5,
            )

            rf_text = "N/A" if right_front_cm is None else f"{right_front_cm:.1f}"
            rb_text = "N/A" if right_back_cm is None else f"{right_back_cm:.1f}"
            print(
                f"\rfront={front_cm:5.1f} cm | rf={rf_text:>5} cm "
                f"| rb={rb_text:>5} cm | y={side_speed:6.3f} m/s "
                f"| yaw={yaw_speed:6.1f} deg/s",
                end="",
                flush=True,
            )

            elapsed = time.monotonic() - loop_started
            if elapsed < period:
                time.sleep(period - elapsed)
    finally:
        chassis.drive_speed(x=0.0, y=0.0, z=0.0)
        if subscribed:
            tof_sensor.unsub_distance()


def main():
    print("[Main] Connecting to RoboMaster via Wi-Fi Direct...")
    ep_robot = robot.Robot()
    logger = None
    robot_initialized = False

    try:
        ep_robot.initialize(conn_type="ap")
        robot_initialized = True
        print("[Main] Connected! SN:", ep_robot.get_sn())

        logger = Logger(ep_robot)
        logger.start_all(10, 10, 10, 10, 10)

        right_sensor = sharp_sensor(ep_robot)
        follow_right_wall(ep_robot, right_sensor)

    except KeyboardInterrupt:
        print("\n[Main] Program stopped by user.")
    except Exception as error:
        print(f"\n[Main] Error occurred: {error}")
    finally:
        print("[Main] Releasing robot resources...")

        if robot_initialized:
            try:
                ep_robot.chassis.drive_speed(x=0.0, y=0.0, z=0.0)
            except Exception:
                pass

            if logger is not None:
                try:
                    logger.stop_all()
                except Exception:
                    pass

            ep_robot.close()

        print("[Main] Disconnected cleanly.")


if __name__ == "__main__":
    main()
