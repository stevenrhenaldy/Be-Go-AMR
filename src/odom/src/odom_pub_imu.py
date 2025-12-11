#!/usr/bin/env python

import rospy
import math
import tf
from std_msgs.msg import Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Pose, Quaternion, Twist, Vector3

# ================= CALIBRATION PARAMETERS =================
# These MUST match the values in your Arduino Sketch
WHEEL_RADIUS = 0.0335       # Meters (Updated from your Arduino code)
WHEEL_BASE = 0.14          # Meters (Updated from your Arduino code)
TICKS_PER_REV = 3853.0     # Encoder ticks per rotation (Updated from your Arduino code)

class OdomPublisher:
    def __init__(self):
        rospy.init_node('odom_publisher')

        # Current Encoder Counts
        self.left_ticks = 0
        self.right_ticks = 0
        
        # Previous Encoder Counts (to calculate delta)
        self.last_left_ticks = 0
        self.last_right_ticks = 0

        # Robot Pose
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0 # Theta (Rotation)

        self.last_time = rospy.Time.now()

        # Subscribers
        rospy.Subscriber("encoder_left", Int32, self.left_callback)
        rospy.Subscriber("encoder_right", Int32, self.right_callback)

        # Publisher
        # self.odom_pub = rospy.Publisher("odom", Odometry, queue_size=50)
        self.odom_pub = rospy.Publisher("wheel/odom", Odometry, queue_size=50)
        

        # TF Broadcaster (Required for Rviz/Navigation)
        self.odom_broadcaster = tf.TransformBroadcaster()

    def left_callback(self, msg):
        self.left_ticks = msg.data

    def right_callback(self, msg):
        self.right_ticks = msg.data

    def update(self):
        current_time = rospy.Time.now()
        
        # 1. Calculate change in ticks
        delta_L_ticks = self.left_ticks - self.last_left_ticks
        delta_R_ticks = self.right_ticks - self.last_right_ticks

        # Update "last" values for next loop
        self.last_left_ticks = self.left_ticks
        self.last_right_ticks = self.right_ticks

        # 2. Calculate distance traveled by each wheel
        # Distance = (Delta Ticks / Total Ticks) * Circumference
        d_left = (delta_L_ticks / TICKS_PER_REV) * (2 * math.pi * WHEEL_RADIUS)
        d_right = (delta_R_ticks / TICKS_PER_REV) * (2 * math.pi * WHEEL_RADIUS)

        # 3. Calculate robot's linear and angular movement
        # d_center = average of both wheels
        d_center = (d_left + d_right) / 2.0
        
        # phi (rotation) = difference / wheelbase
        # Note: We subtract (right - left) because standard ROS coordinates:
        # Left wheel forward > Right wheel forward = Turn Right (Negative Rotation)
        # Right wheel forward > Left wheel forward = Turn Left (Positive Rotation)
        phi = (d_right - d_left) / WHEEL_BASE

        # 4. Update global position (Integrate)
        dt = (current_time - self.last_time).to_sec()
        self.last_time = current_time

        if dt == 0: return # Prevent division by zero

        if d_center != 0:
            # Simple approximation (Runge-Kutta 2nd order is better but this works for diff drive)
            delta_x = d_center * math.cos(self.th)
            delta_y = d_center * math.sin(self.th)
            self.x += delta_x
            self.y += delta_y
        
        self.th += phi

        # 5. Publish TF and Odom
        # Create Quaternion from Yaw (ROS uses Quaternions for rotation)
        odom_quat = tf.transformations.quaternion_from_euler(0, 0, self.th)

        # Broadcast TF: odom -> base_link
        # This allows Rviz to know where the robot is relative to the starting point
        self.odom_broadcaster.sendTransform(
            (self.x, self.y, 0.),
            odom_quat,
            current_time,
            "base_link",
            "odom"
        )

        # Publish Odom Message
        odom = Odometry()
        odom.header.stamp = current_time
        odom.header.frame_id = "odom"
        
        # Set the position
        odom.pose.pose = Pose(Point(self.x, self.y, 0.), Quaternion(*odom_quat))
        
        # Set the velocity
        odom.child_frame_id = "base_link"
        if dt > 0:
            odom.twist.twist = Twist(Vector3(d_center/dt, 0, 0), Vector3(0, 0, phi/dt))

        self.odom_pub.publish(odom)

if __name__ == '__main__':
    try:
        node = OdomPublisher()
        rate = rospy.Rate(10) # 10hz update rate
        
        # Wait for first messages to arrive to set baseline
        rospy.sleep(1)
        node.last_left_ticks = node.left_ticks
        node.last_right_ticks = node.right_ticks
        
        while not rospy.is_shutdown():
            node.update()
            rate.sleep()
    except rospy.ROSInterruptException:
        pass
