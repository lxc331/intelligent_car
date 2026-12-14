"""Raw LaserScan validation plus fixed forward/side safety sectors."""
import math
import threading


FORWARD_HALF_ANGLE = 30.
JOINT_FORWARD_HALF_ANGLE = 15.
SIDE_REAR_ANGLE = 120.
SIDE_STOP_DISTANCE = .15


def sector_distances(ranges, angle_min, angle_increment):
    """Return nearest front/left/right ranges and ignore everything behind."""
    front = joint_front = left = right = None
    start = float(angle_min)
    increment = float(angle_increment)
    for index, value in enumerate(ranges):
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            continue
        if not math.isfinite(value) or value <= 0:
            continue
        angle = math.atan2(math.sin(start + index * increment),
                           math.cos(start + index * increment))
        degrees = math.degrees(angle)
        if abs(degrees) <= JOINT_FORWARD_HALF_ANGLE:
            joint_front = value if joint_front is None else min(joint_front, value)
        if abs(degrees) <= FORWARD_HALF_ANGLE:
            front = value if front is None else min(front, value)
        elif FORWARD_HALF_ANGLE < degrees <= SIDE_REAR_ANGLE:
            left = value if left is None else min(left, value)
        elif -SIDE_REAR_ANGLE <= degrees < -FORWARD_HALF_ANGLE:
            right = value if right is None else min(right, value)
    return dict(front_distance=front, left_side_distance=left,
                right_side_distance=right, joint_front_distance=joint_front)


class LaserMonitor:
    TIMEOUT = .55

    def __init__(self):
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.stamp = None
            self.sequence = 0
            self.view = dict(received_at=0.,sequence=0,ranges=(),left=None,right=None,nearest=None,
                             front_distance=None,joint_front_distance=None,
                             left_side_distance=None,right_side_distance=None,
                             error="等待 /scan_raw 雷达数据")

    def update(self, msg, received_at):
        stamp = None
        try:
            header = msg["header"]
            if header.get("frame_id","").lstrip("/")!="lidar_frame":
                raise ValueError("雷达坐标系不是 lidar_frame")
            stamp = (int(header["stamp"]["sec"]),int(header["stamp"]["nanosec"]))
            ranges = msg["ranges"]
            start,increment = float(msg["angle_min"]),float(msg["angle_increment"])
            minimum,maximum = float(msg["range_min"]),float(msg["range_max"])
            if not isinstance(ranges,(list,tuple)) or not 100<=len(ranges)<=10000:
                raise ValueError("雷达点数不完整")
            if not all(math.isfinite(v) for v in (start,increment,minimum,maximum,received_at)):
                raise ValueError("雷达参数不是有限数值")
            if increment<=0 or not 5.5<=increment*(len(ranges)-1)<=6.5 or not 0<=minimum<maximum<=10000:
                raise ValueError("需要完整的正角度增量扫描及有效量程")
            clean = tuple(float(v) if isinstance(v,(int,float)) and not isinstance(v,bool)
                          and math.isfinite(v) and 0<v<=maximum else None for v in ranges)
            count = int(math.radians(45.)/increment+.5)
            left = [v for v in clean[:count] if v is not None]
            right = [v for v in clean[::-1][:count] if v is not None]
            good = [v for v in clean if v is not None]
            sectors = sector_distances(clean, start, increment)
            view = dict(received_at=received_at,error="",ranges=clean,angle_min=start,angle_increment=increment,
                        range_min=minimum,range_max=maximum,left=min(left) if left else None,
                        right=min(right) if right else None,nearest=min(good) if good else None,
                        **sectors)
        except (KeyError,ValueError,TypeError,OverflowError) as exc:
            view = dict(received_at=received_at,ranges=(),left=None,right=None,nearest=None,
                        front_distance=None,joint_front_distance=None,
                        left_side_distance=None,right_side_distance=None,
                        error="无效雷达数据："+str(exc))
        with self.lock:
            if stamp is not None and stamp==self.stamp:
                return False
            self.stamp = stamp
            self.sequence += 1
            self.view = dict(view,sequence=self.sequence)
        return True

    def snapshot(self):
        with self.lock:
            return dict(self.view)
