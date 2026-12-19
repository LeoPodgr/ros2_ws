#!/usr/bin/env python3
"""ROS 2 Humble / Gazebo Harmonic. Run alongside heavy-start.sh, only in simulation."""
import math
import os
import signal
import subprocess
import time

TOPIC = '/model/wildthumper/odometry'
ZERO = (0.,)*6

class Cycle:
    def __init__(self):
        self.moving = False
        self.since = None
        self.start = 0.
        self.last = None

    def step(self, t, speed):
        if self.last is not None and (t < self.last or t-self.last > 1):
            self.__init__()
        self.last = t
        change = speed < .035 if self.moving else speed > .08
        if not change:
            self.since = None
        elif self.since is None:
            self.since = t
        elif t-self.since >= (.55 if self.moving else .25):
            self.moving = not self.moving
            self.start = t
            self.since = None
        if not self.moving:
            return ZERO
        a = (t-self.start)*math.tau/6
        x,y = math.sin(a), (1-math.cos(a))/2
        return (.36*x, .20*y, -.16*y, .18*x, .14*y, -.18*x)

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64
    rclpy.init()
    node = rclpy.create_node('heavy_motion_arm')
    pubs = [node.create_publisher(Float64, f'/arm/j{i}/cmd_pos', 1) for i in range(1,7)]
    def send(values):
        for p,v in zip(pubs,values):
            p.publish(Float64(data=v))
    cycle = Cycle()
    last_rx = None
    last_sent = -1.
    def callback(msg):
        nonlocal last_rx, last_sent
        vel = msg.twist.twist.linear
        speed = math.hypot(vel.x, vel.y)
        if not math.isfinite(speed):
            return
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        if last_rx is None:
            print('Одометрия получена. Жду движения базы.',flush=True)
        last_rx = time.monotonic()
        before = cycle.moving
        cmd = cycle.step(t,speed)
        if before != cycle.moving:
            print('Цикл руки запущен' if cycle.moving else 'База остановилась. Возвращаю руку.',flush=True)
        if before != cycle.moving or t<last_sent or t-last_sent >= (.045 if cycle.moving else .5):
            send(cmd)
            last_sent = t
    sub = node.create_subscription(Odometry, TOPIC, callback, qos_profile_sensor_data)
    bridge = None
    try:
        bridge = subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge',
            TOPIC+'@nav_msgs/msg/Odometry[gz.msgs.Odometry'],start_new_session=True)
        warn = time.monotonic()+10
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.15)
            now=time.monotonic()
            if bridge.poll() is not None:
                raise SystemExit('Мост одометрии завершился. Проверьте ros_gz_bridge.')
            if last_rx is not None and now-last_rx > 2:
                send(ZERO)
                cycle = Cycle()
                last_rx = None
                last_sent = -1.
                print('Нет одометрии. Цикл остановлен.',flush=True)
            if now>=warn:
                if last_rx is None:
                    print('Жду '+TOPIC+' — проверьте Gazebo и SITL.',flush=True)
                if not all(p.get_subscription_count() for p in pubs):
                    print('Не все топики руки подключены. Проверьте heavy-start.sh.',flush=True)
                warn=now+10
    except KeyboardInterrupt:
        pass
    finally:
        if bridge is not None and bridge.poll() is None:
            os.killpg(bridge.pid,signal.SIGINT)
            try:
                bridge.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(bridge.pid,signal.SIGTERM)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
