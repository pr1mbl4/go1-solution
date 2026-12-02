#!/usr/bin/env python3
# T5: страховка трансформации map -> odom.
#
# На очной проверке T5 публикация map -> odom от SLAM срывалась на
# ранней стадии испытания: поток публикации slam_toolbox ставит штамп
# последнего скана, прошедшего MessageFilter, поэтому при прекращении
# доставки сканов (лаг одометрии, зависание обработки) transform
# продолжал издаваться, но со штампом 10.860 с при растущем /clock.
# Nav2 терял позу в frame map и не доводил робота до цели.
# Watchdog оценивает именно ВОЗРАСТ ШТАМПА map -> odom: пока он свежий,
# watchdog молчит. Если штамп отстаёт от текущего времени больше
# STALE_AFTER секунд, watchdog публикует последнее известное
# преобразование (или тождественное, если SLAM ничего не успел дать)
# с текущим штампом, и навигация продолжается по одометрии. Как только
# штамп SLAM снова свежий, watchdog замолкает.
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

PARENT = 'map'
CHILD = 'odom'
STALE_AFTER = 0.5     # с: порог возраста ШТАМПА map -> odom для подмены
FALLBACK_AFTER = 5.0  # с: ожидание первой публикации SLAM от старта узла
RATE_HZ = 20.0        # Гц: частота публикации в режиме подмены


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class TfWatchdog(Node):

    def __init__(self):
        super().__init__('tf_watchdog')
        # /tf в Humble: reliable, volatile, depth 100
        qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_tf)
        self.broadcaster = TransformBroadcaster(self)
        self.last_tf = None       # последнее чужое map -> odom
        self.own_stamp = None     # штамп нашей последней подмены (echo-фильтр)
        self.substituting = False
        self.t0 = self.now_sec()
        self.create_timer(1.0 / RATE_HZ, self.tick)

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def foreign_age(self):
        """Возраст ШТАМПА последней чужой публикации map -> odom."""
        if self.last_tf is None:
            return None
        return self.now_sec() - stamp_sec(self.last_tf.header.stamp)

    def on_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id != PARENT or tr.child_frame_id != CHILD:
                continue
            if self.own_stamp is not None and tr.header.stamp == self.own_stamp:
                continue  # эхо нашей собственной подмены
            fresh_before = self.foreign_age()
            self.last_tf = tr
            if (self.substituting and fresh_before is not None
                    and fresh_before < STALE_AFTER):
                self.substituting = False
                self.get_logger().warning(
                    'map -> odom stamps are fresh again, watchdog is silent')

    def tick(self):
        age = self.foreign_age()
        if age is not None and age < STALE_AFTER:
            return
        if age is None and self.now_sec() - self.t0 < FALLBACK_AFTER:
            return
        if not self.substituting:
            self.substituting = True
            origin = ('last known transform' if self.last_tf is not None
                      else 'identity (SLAM never published)')
            stale_for = age if age is not None else self.now_sec() - self.t0
            self.get_logger().warning(
                'map -> odom stamp is %.1f s old, watchdog publishes %s'
                % (stale_for, origin))
        tr = TransformStamped()
        tr.header.frame_id = PARENT
        tr.child_frame_id = CHILD
        tr.header.stamp = self.get_clock().now().to_msg()
        if self.last_tf is not None:
            tr.transform = self.last_tf.transform
        self.own_stamp = tr.header.stamp
        self.broadcaster.sendTransform(tr)


def main(args=None):
    rclpy.init(args=args)
    node = TfWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
