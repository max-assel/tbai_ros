#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tbai_ros_msgs.msg import RbdState
import numpy as np

class GlobalPathVelocityGenerator:
    def __init__(self, world_name, planner_name):
        self.world_name = world_name
        self.planner_name = planner_name
        rospy.loginfo(f"GlobalPathVelocityGenerator initialized for world: {self.world_name} with planner: {self.planner_name}")
        # Additional initialization code here

        if (self.world_name == "balance_beam"):
            self.global_goal = [2.0, 0.0, 0.575]
        # elif (self.world_name == "gap_stones"):
        #     self.global_goal = [0.0, -4.50, 0.575]
        # elif (self.world_name == "gap_stones_spaced"):
        #     self.global_goal = [0.0, -4.50, 0.575]            
        elif (self.world_name == "pegboard"):
            self.global_goal = [3.5, 1.4, 0.575]                  
        elif (self.world_name == "ramp_10"):
            self.global_goal = [2.5, 0.0, 0.85]
        elif (self.world_name == "ramped_balance_beam"):
            self.global_goal = [-8.50, 0.50, 0.575]
        elif (self.world_name == "ramped_stepping_stones"):
            self.global_goal = [-8.0, 7.50, 0.575]     
        elif (self.world_name == "rubble"):
            self.global_goal = [3.5, 1.4, 0.575]       
        elif (self.world_name == "sparse_stones"):
            self.global_goal = [2.0, 1.4, 0.575]             
        elif (self.world_name == "side_stones"):
            self.global_goal = [2.0, 0.0, 0.575]
        elif (self.world_name == "stairs"):
            self.global_goal = [3.0, 0.0, 1.5]                      
        else:
            rospy.logwarn(f"Unknown world name: {self.world_name}. Using default global goal.")
            raise Exception("[GlobalPathVelocityGenerator] Unknown world name")

        if (self.planner_name == "DTC"):
            self.vel_offset = [0.0, 0.0, -0.05]
        else:
            self.vel_offset = [0.0, 0.0, 0.0]
        # The runner loads the map-specific routes from config/world_waypoints.yaml.
        # Direct rosrun callers can still supply a private ~waypoints list.
        if not rospy.get_param("~use_waypoints", True):
            waypoints = []
        elif rospy.has_param("~waypoint_routes"):
            routes = rospy.get_param("~waypoint_routes")
            waypoints = routes[self.world_name]
        else:
            waypoints = rospy.get_param("~waypoints", [])

        self.targets = []
        for point in waypoints:
            xy = np.asarray(point, dtype=float)
            self.targets.append(xy)

        self.targets.append(np.asarray(self.global_goal[:2], dtype=float))
        self.target_index = 0

        self.waypoint_tolerance = float(rospy.get_param("~waypoint_tolerance", 0.15))

        self.latest_state = None
        self.state_subscriber = rospy.Subscriber("anymal_d/state", RbdState, self.state_callback)
        self.velocity_publisher = rospy.Publisher("cmd_vel", Twist, queue_size=10)
        self.target_publisher = rospy.Publisher("~waypoint_target", String, queue_size=1, latch=True)
        self.publish_target()

    def publish_target(self):
        x, y = self.targets[self.target_index]
        label = ("final goal" if self.target_index == len(self.targets) - 1
                 else f"waypoint {self.target_index + 1}/{len(self.targets) - 1}")
        self.target_publisher.publish(String(data=f"Traveling to {label}: x={x:.2f}, y={y:.2f}"))

    def state_callback(self, msg):
        self.latest_state = msg

    def send_velocity(self):
        state = self.latest_state
        if state is None:
            return

        # rospy.loginfo(f"Received RbdState message: {msg}")
        # Velocity generation logic here
        current_pose = state.rbd_state[:6]  # Assuming first 6 elements are orientation and position
        rospy.loginfo(f"Current Pose: {current_pose}")

        current_position = current_pose[3:6]

        rospy.loginfo(f"Current Position: {current_position}")

        current_xy = np.asarray(current_position[:2], dtype=float)

        while True:
            target_xy = self.targets[self.target_index]
            delta_xy = target_xy - current_xy
            distance = np.linalg.norm(delta_xy)

            final_target = self.target_index == len(self.targets) - 1
            tolerance = 0.25 if final_target else self.waypoint_tolerance

            if distance >= tolerance:
                break

            if final_target:
                self.velocity_publisher.publish(Twist())
                return

            self.target_index += 1
            self.publish_target()
            rospy.loginfo(
                "Advancing to target %d/%d",
                self.target_index + 1,
                len(self.targets),
            )

        rbt_to_goal_pos_odom_frame = delta_xy
        rbt_to_goal_dir_odom_frame = delta_xy / distance

        rospy.loginfo(f"Robot to Goal: {rbt_to_goal_pos_odom_frame}")

        # Transform into robot frame
        
        yaw = current_pose[2]
        rotation_matrix = np.array([
            [np.cos(-yaw), -np.sin(-yaw)],
            [np.sin(-yaw),  np.cos(-yaw)]
        ])
        
        dir_to_goal_robot_frame = rotation_matrix.dot(rbt_to_goal_dir_odom_frame[0:2]) # Only x and y

        rospy.loginfo(f"Direction to Goal in Robot Frame: {dir_to_goal_robot_frame}")

        lin_speed = 0.25  # m/s
        ang_speed = 0.25  # rad/s

        angular_error = np.arctan2(dir_to_goal_robot_frame[1], dir_to_goal_robot_frame[0])
        rospy.loginfo(f"Angular Error: {angular_error}")
        ang_command = ang_speed * angular_error

        # Generate velocity command
        velocity_command = Twist()
        velocity_command.linear.x = lin_speed * dir_to_goal_robot_frame[0] + self.vel_offset[0]
        velocity_command.linear.y = lin_speed * dir_to_goal_robot_frame[1] + self.vel_offset[1]
        velocity_command.angular.z = ang_command + self.vel_offset[2]

        rospy.loginfo(f"Publishing Velocity Command: linear_x={velocity_command.linear.x}, linear_y={velocity_command.linear.y}, angular_z={velocity_command.angular.z}")
        
        # Publish velocity command
        self.velocity_publisher.publish(velocity_command)

def main():
    rospy.init_node("global_path_velocity_generator", anonymous=True)

    # Get environment argument
    world_name = rospy.get_param("~world", "default")
    planner_name = rospy.get_param("~planner", "default_planner")

    generator = GlobalPathVelocityGenerator(world_name, planner_name)

    # Start the generator
    rate = rospy.Rate(10)  # 10 Hz
    while not rospy.is_shutdown():
        generator.send_velocity()
        rate.sleep()


if __name__ == "__main__":
  main()
