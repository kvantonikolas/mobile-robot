#!/usr/bin/env python3

# Ros imports
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Header, Int8
from geometry_msgs.msg import Point, Vector3, Vector3Stamped, Quaternion, QuaternionStamped
from sensor_msgs.msg import Imu

# Math imports
import numpy as np

def quaternion_to_euler(w, x, y, z):
    """Converts quaternions with components w, x, y, z into a tuple (roll, pitch, yaw)"""
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x**2 + y**2)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    pitch = np.where(np.abs(sinp) >= 1, np.sign(sinp) * np.pi / 2, np.arcsin(sinp))

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y**2 + z**2)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

class mymobibot_follower():

    def __init__(self,rate):

        # linear and angular velocity
        self.velocity = Twist()

        # sensors
        self.sonar_F = Range()
        self.sonar_FL = Range()
        self.sonar_FR = Range()
        self.sonar_L = Range()
        self.sonar_R = Range()

        self.imu = Imu()
        self.imu_yaw = 0.0 # (-pi, pi]

        # Publishers
        self.velocity_pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
        
        # Subscribers 
        self.sonar_front_sub = rospy.Subscriber('/ultrasonic__hc_sr04/front', Range, self.sonar_front_callback, queue_size=1)
        self.sonar_frontleft_sub = rospy.Subscriber('/ultrasonic__hc_sr04/front_left', Range, self.sonar_frontleft_callback, queue_size=1)
        self.sonar_frontright_sub = rospy.Subscriber('/ultrasonic__hc_sr04/front_right', Range, self.sonar_frontright_callback, queue_size=1)
        self.sonar_left_sub = rospy.Subscriber('/ultrasonic__hc_sr04/left', Range, self.sonar_left_callback, queue_size=1)
        self.sonar_right_sub = rospy.Subscriber('/ultrasonic__hc_sr04/right', Range, self.sonar_right_callback, queue_size=1)
        self.imu_sub = rospy.Subscriber('/imu_bno055/imu', Imu, self.imu_callback, queue_size=1)

        #Publishing rate
        self.period = 1.0/rate
        self.pub_rate = rospy.Rate(rate)

        self.publish()

    #SENSING CALLBACKS
    def imu_callback(self, msg):
        self.imu = msg
        (roll, pitch, self.imu_yaw) = quaternion_to_euler(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)

    def sonar_front_callback(self, msg):
        self.sonar_F = msg

    def sonar_frontleft_callback(self, msg):
        self.sonar_FL = msg

    def sonar_frontright_callback(self, msg):
        self.sonar_FR = msg

    def sonar_left_callback(self, msg):
        self.sonar_L = msg

    def sonar_right_callback(self, msg):
        self.sonar_R = msg

    def publish(self):

        # set configuration
        tmp_rate = rospy.Rate(1)
        tmp_rate.sleep()

        # ---------- folower initialization ----------
        rostime_now = rospy.get_rostime()
        time_now = rostime_now.to_nsec()
        state = 0
        d0 = 0.06
        kd = 0
        kp = 5
        prev_left = 0 

        while not rospy.is_shutdown():
            
            sonar_front = self.sonar_F.range 
            sonar_fleft = self.sonar_FL.range
            sonar_fright = self.sonar_FR.range 
            sonar_left = self.sonar_L.range
            sonar_right = self.sonar_R.range 
            yaw = self.imu_yaw

            # input from sonars and imu
            print("----------SONARS----------")
            print("front : ", sonar_front)
            print("front_left : ", sonar_fleft)
            print("front_right : ", sonar_fright)
            print("left : ", sonar_left)
            print("right : ", sonar_right)
            print("IMU : ", yaw)
            
            # controll signals
            # self.velocity.angular.z = 0.0
            # self.velocity.linear.x = 0.0

            ########## main code for follower ##########
            
            print(state)

            if state == 0:    # searching for wall
                if min(sonar_front, sonar_fright) <= d0: # and  sonar_fleft,
                    state = 1   # wall found -> turn left
            elif state == 1:  # turning left
                if sonar_fright > sonar_right and sonar_front > 2*d0:
                    state = 2  # turned enough, now follow the wall
            else:  # following the wall
                if min(sonar_front, sonar_fright) <= d0: # wall ahead -> turn left
                    state = 1

            # find the wall
            if state == 0:
                self.velocity.angular.z = 0
                self.velocity.linear.x = 0.1*(sonar_front - d0) + 0.05

            # turn right
            elif state == 1:
                self.velocity.angular.z = 1.5
                self.velocity.linear.x = 0

            # follow the wall
            else:
                if min(sonar_right,sonar_fright) < 0.08:
                    self.velocity.angular.z = kp*(d0 - sonar_right) + kd*(prev_left - sonar_right)/dt    # PD control
                self.velocity.linear.x = 0.1*(sonar_front - d0) + 0.05

            # Calculate time interval (in case is needed)
            prev_left = sonar_right
            time_prev = time_now
            rostime_now = rospy.get_rostime()
            time_now = rostime_now.to_nsec()
            dt = (time_now - time_prev)/1e9

            ########## end of main code for follower ##########

            
            # Publish the new joint's angular positions
            self.velocity_pub.publish(self.velocity)

            self.pub_rate.sleep()

    def turn_off(self):
        pass

def test_py():
    
    # Starts the controll node
    rospy.init_node('test', anonymous=True)
    
    # Reading parameters set in launch file
    rate = rospy.get_param("/rate")

    test = mymobibot_follower(rate)
    rospy.on_shutdown(test.turn_off)
    rospy.spin()

if __name__ == '__main__':
    try:
        test_py()
    except rospy.ROSInterruptException:
        pass


