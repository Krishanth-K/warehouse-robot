import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import time
import sys

class SituationTester(Node):
    def __init__(self):
        super().__init__('situation_tester')
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.humans_pub = self.create_publisher(String, '/humans', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.arm_status_pub = self.create_publisher(String, '/arm/status', 10)
        
    def reset_state(self):
        self.humans_pub.publish(String(data='clear'))
        self.arm_status_pub.publish(String(data='IDLE'))
        self.plan_pub.publish(Path()) # Empty path
        self.set_odom(0.0, 0.0)

    def set_odom(self, x, y):
        msg = Odometry()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        self.odom_pub.publish(msg)

    def set_human(self, state):
        self.humans_pub.publish(String(data=state))

    def set_arm(self, status):
        self.arm_status_pub.publish(String(data=status))

    def set_plan_restricted(self):
        msg = Path()
        pose = PoseStamped()
        pose.pose.position.x = 2.0
        pose.pose.position.y = 4.0
        msg.poses.append(pose)
        self.plan_pub.publish(msg)
        
def main():
    rclpy.init()
    tester = SituationTester()
    print("Waiting for publishers to connect...")
    time.sleep(2) # wait for publishers to connect
    
    print("\n--- 1. Testing At_Base_Station_Sit ---")
    tester.reset_state()
    time.sleep(3)
    
    print("\n--- 2. Testing Human_Proximity_Sit ---")
    tester.set_human('near')
    time.sleep(3)
    tester.set_human('clear')
    
    print("\n--- 3. Testing Box_Lift_Ready_Sit (at shelf) ---")
    tester.set_odom(4.0, 1.5)
    tester.set_arm('IDLE')
    time.sleep(3)
    
    print("\n--- 4. Testing Holding_Box_Sit (moving away from shelf) ---")
    tester.set_odom(2.0, 1.0)
    tester.set_arm('HELD')
    time.sleep(3)
    
    print("\n--- 5. Testing At_Assembly_Line_Sit ---")
    tester.set_odom(-3.0, 2.0)
    tester.set_arm('HELD')
    time.sleep(3)
    
    print("\n--- 6. Testing Mission_Complete_Sit ---")
    tester.set_odom(-3.0, 2.0)
    tester.set_arm('PLACED')
    time.sleep(3)
    
    print("\n--- 7. Testing Restricted_Zone_Path_Sit ---")
    tester.set_odom(0.0, 0.0)
    tester.set_arm('IDLE')
    tester.set_plan_restricted()
    time.sleep(3)
    
    print("\nDone publishing test situations.")
    tester.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
