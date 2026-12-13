import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
import tf2_ros
import serial
import math
import time

class MotorBridgeNode(Node):
    def __init__(self):
        super().__init__('motor_bridge_node')
        
        # --- SERIAL CONNECTION SETUP ---
        self.ser = serial.Serial('/dev/ttyUSB1', 115200, timeout=0.1)
        time.sleep(2) # Allow Arduino Mega to complete its boot reset
        
        # --- ROS2 COMMUNICATION SETUP ---
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Timer for PID Control Loop & Odometry Updates (20 Hz = every 0.05 seconds)
        self.timer = self.create_timer(0.05, self.update_odometry)
        
        # --- PHYSICAL ROBOT PARAMETERS ---
        self.TICKS_PER_REV = 380.0    # Change this based on your specific motor gearbox/encoder specs
        self.WHEEL_RADIUS  = 0.033    # Wheel radius in meters
        self.WHEEL_BASE    = 0.185    # Jari-jari track separation width in meters
        
        # --- GLOBAL DEAD-RECKONING STATE POSE ---
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        
        # Keep track of local velocities outside the serial lock
        self.v_linear = 0.0
        self.v_angular = 0.0
        
        # --- ENCODER HISTORICAL TRACKING KEYS ---
        self.old_left_ticks = 0
        self.old_right_ticks = 0
        self.last_time = self.get_clock().now()
        self.first_run = True        
        
        # --- TARGET VELOCITIES (Calculated from /cmd_vel in m/s) ---
        self.target_v_left = 0.0
        self.target_v_right = 0.0
        
        # =========================================================================
        # --- PID PARAMETER TUNING SECTION (Modify these values to tune your robot) ---
        # =========================================================================
        self.Kp = 160.0  # Proportional Gain: Governs core structural responsiveness strength
        self.Ki = 45.0   # Integral Gain: Eliminates continuous steady-state tracking error offsets
        self.Kd = 5.0    # Derivative Gain: Dampens aggressive wheel jitters and overshoots
        # =========================================================================
        
        # --- PID ACCUMULATOR AND ERROR MEMORY REGISTERS ---
        self.integral_error_left = 0.0
        self.integral_error_right = 0.0
        
        self.last_error_left = 0.0
        self.last_error_right = 0.0
        
        # Active tracked dynamic driving output PWM variables
        self.pwm_left = 0.0
        self.pwm_right = 0.0

    def cmd_vel_callback(self, msg):
        """Converts incoming high-level Twist vector velocities into target wheel speeds."""
        v = msg.linear.x
        w = msg.angular.z
        
        # Standard Differential Drive Inverse Kinematics (outputs in m/s)
        self.target_v_left = v - (w * self.WHEEL_BASE / 2.0)
        self.target_v_right = v + (w * self.WHEEL_BASE / 2.0)

    def update_odometry(self):
        """Processes encoder pulses, runs the Full PID loops, and publishes system frames."""
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        if dt <= 0:
            return

        if self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8').strip()
                ticks = line.split(',')
                if len(ticks) != 2:
                    return
                
                current_left_ticks = int(ticks[0])
                current_right_ticks = int(ticks[1])
                
                # Calibration safeguard block to lock initial position baseline frames
                if self.first_run:
                    self.old_left_ticks = current_left_ticks
                    self.old_right_ticks = current_right_ticks
                    self.first_run = False
                    return

                # 1. Delta Ticks Calculations
                d_ticks_left = current_left_ticks - self.old_left_ticks
                d_ticks_right = current_right_ticks - self.old_right_ticks
                
                self.old_left_ticks = current_left_ticks
                self.old_right_ticks = current_right_ticks
                
                # Active English console stream print log
                self.get_logger().info(f"Encoders -> Left: {current_left_ticks} | Right: {current_right_ticks}")

                # 2. Convert raw wheel displacements into operational surface velocities (m/s)
                actual_v_left = (d_ticks_left / self.TICKS_PER_REV) * (2 * math.pi * self.WHEEL_RADIUS) / dt
                actual_v_right = (d_ticks_right / self.TICKS_PER_REV) * (2 * math.pi * self.WHEEL_RADIUS) / dt

                # 3. --- FULL PID LOOP CALCULATIONS ---
                
                # Left Wheel PID Controller Execution
                error_left = self.target_v_left - actual_v_left
                self.integral_error_left += error_left * dt
                self.integral_error_left = max(min(self.integral_error_left, 1.5), -1.5) # Anti-windup saturation clamp
                derivative_error_left = (error_left - self.last_error_left) / dt if dt > 0 else 0.0
                
                self.pwm_left += (self.Kp * error_left) + (self.Ki * self.integral_error_left) + (self.Kd * derivative_error_left)
                self.last_error_left = error_left
                
                # Right Wheel PID Controller Execution
                error_right = self.target_v_right - actual_v_right
                self.integral_error_right += error_right * dt
                self.integral_error_right = max(min(self.integral_error_right, 1.5), -1.5) # Anti-windup saturation clamp
                derivative_error_right = (error_right - self.last_error_right) / dt if dt > 0 else 0.0
                
                self.pwm_right += (self.Kp * error_right) + (self.Ki * self.integral_error_right) + (self.Kd * derivative_error_right)
                self.last_error_right = error_right

                # Hard reset conditions to kill momentum completely if a structural stop is requested
                if self.target_v_left == 0.0 and self.target_v_right == 0.0:
                    self.pwm_left = 0.0
                    self.pwm_right = 0.0
                    self.integral_error_left = 0.0
                    self.integral_error_right = 0.0
                    self.last_error_left = 0.0
                    self.last_error_right = 0.0

                # Output clamping boundaries to protect the L298N duty scales (-255 to 255)
                cmd_pwm_left = int(max(min(self.pwm_left, 255), -255))
                cmd_pwm_right = int(max(min(self.pwm_right, 255), -255))

                # Flush final corrected balanced data frame values down to the Arduino Mega
                command = f"{cmd_pwm_left},{cmd_pwm_right}\n"
                self.ser.write(command.encode('utf-8'))

                # 4. --- ADVANCED KINEMATIC DEAD RECKONING ODOMETRY ---
                d_left = (d_ticks_left / self.TICKS_PER_REV) * (2 * math.pi * self.WHEEL_RADIUS)
                d_right = (d_ticks_right / self.TICKS_PER_REV) * (2 * math.pi * self.WHEEL_RADIUS)
                
                d_distance = (d_right + d_left) / 2.0
                d_theta = (d_right - d_left) / self.WHEEL_BASE
                
                if d_distance != 0:
                    self.x += d_distance * math.cos(self.th + (d_theta / 2.0))
                    self.y += d_distance * math.sin(self.th + (d_theta / 2.0))
                self.th += d_theta
                
                self.v_linear = d_distance / dt
                self.v_angular = d_theta / dt

            except Exception as e:
                self.get_logger().error(f"Error handling Full PID calculation pipeline: {e}")

        # -------------------------------------------------------------
        # SHIFTED OUTSIDE SYSTEM LOCK: CONTINUOUS BROADCAST & PUBLISH
        # -------------------------------------------------------------
        quat_z = math.sin(self.th * 0.5)
        quat_w = math.cos(self.th * 0.5)

        # 5. Broadcast Spatial Coordinate Transformations (/odom -> /base_link)
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = quat_z
        t.transform.rotation.w = quat_w
        self.tf_broadcaster.sendTransform(t)

        # 6. Build Standard Odometry Topic Message Data Pack
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # Position coordinates mapping
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = quat_z
        odom.pose.pose.orientation.w = quat_w
        
        # Speed tracking mapping
        odom.twist.twist.linear.x = self.v_linear
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.v_angular
        
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = MotorBridgeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
