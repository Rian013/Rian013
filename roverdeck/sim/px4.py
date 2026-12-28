"""PX4 v1.15 SITL message adapter. Output is isolated from /fmu/in by default."""
import math
import time


def ned(v):
    return [float(v.y), float(v.x), float(-v.z)]


def main():
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node('deck_px4_preview')
    mode = node.create_publisher(OffboardControlMode,'/roverdeck/px4/offboard_control_mode',5)
    target = node.create_publisher(TrajectorySetpoint,'/roverdeck/px4/trajectory_setpoint',5)
    latest = {}

    def receive(msg):
        latest['cmd'] = (time.monotonic(), ned(msg.twist.linear))

    def report(pos):
        if pos.v_xy_valid and pos.v_z_valid:
            node.get_logger().info(f'SITL velocity ENU {pos.vy:.2f} {pos.vx:.2f} {-pos.vz:.2f}',
                                   throttle_duration_sec=1.)

    def tick():
        if 'cmd' not in latest:
            return
        then, velocity = latest['cmd']
        if time.monotonic()-then > .15 or not all(map(math.isfinite, velocity)):
            return
        stamp = node.get_clock().now().nanoseconds//1000
        heartbeat = OffboardControlMode(timestamp=stamp,velocity=True)
        msg = TrajectorySetpoint(timestamp=stamp)
        msg.position = msg.acceleration = msg.jerk = [math.nan]*3
        msg.yaw = msg.yawspeed = math.nan
        msg.velocity = velocity
        mode.publish(heartbeat)
        target.publish(msg)

    node.create_subscription(TwistStamped,'/roverdeck/cmd',receive,5)
    node.create_subscription(VehicleLocalPosition,'/fmu/out/vehicle_local_position',
                             report,qos_profile_sensor_data)
    node.create_timer(.05,tick)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
