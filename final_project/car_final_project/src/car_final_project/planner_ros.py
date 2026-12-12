from os import path
from hw5_pkg.controller import time_parameterize_ramp_up_ramp_down
from tf.transformations import quaternion_from_euler
import rospy
import numpy as np
from nav_msgs.msg import Path
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped
from hw5_pkg import map_geometry as geometry
from hw5_pkg.paths import densify
from planning.problems import R2Problem
from planning.roadmap import Roadmap
from planning.samplers import HaltonSampler
from planning.search import ASTARPlanner, RRTPlanner
from car_final_project import poses as utils




class PlannerROSWithControl:
   def __init__(self, controller):
       self.controller = controller


   def plan(self, start, goal, free, info, method):
       problem = R2Problem(free, check_resolution=0.5)
       a, b = geometry.world_to_map([start, goal], info)[:, :2]
       # if not problem.check_state_validity(np.array([a,b])).all():
       #     raise ValueError("Waypoint or robot is outside footprint-clear space")
       if method == "direct":
           if not problem.check_edge_validity(a, b):
               print("WARNING: Direct line crosses an obstacle")
           points = [a,b]
       elif method == "astar":
           rm = Roadmap(problem, HaltonSampler(problem.extents), 200, 0.65/info.resolution)
           first = rm.add_node(a, True)
           last = rm.add_node(b, False)
           indices, _ = ASTARPlanner(rm).Plan(first, last)
           points = rm.vertices[indices]
       elif method == "rrt":
           points = RRTPlanner(problem, free, bias=0.1, eta=1.0, max_iter=10000).Plan(a,b)
           if points is None or len(points) < 2:
               raise ValueError("HW4 RRT could not connect the waypoints")
       else:
           raise ValueError("planner must be direct, astar or rrt")
       return densify(geometry.map_to_world(points, info))


   def send_path(self, path_states):
       """Send a planned path to the controller."""
       # QUESTION 1.2 BEGINS
       # Send a map-frame nav_msgs/Path and speed to the controller.
       # Hint: you will need to get `speed` (which is a ros parameter) // (i found in controllers.yaml)
       speed = rospy.get_param("~speed")
       path_msg = Path()
       path_msg.header = Header(stamp=rospy.Time.now(), frame_id="map")
       for state in path_states:
           p = PoseStamped()
           p.header = path_msg.header
           p.pose.position.x = float(state[0])
           p.pose.position.y = float(state[1])
           qx, qy, qz, qw = quaternion_from_euler(0, 0, float(state[2]))
           p.pose.orientation.x = qx
           p.pose.orientation.y = qy
           p.pose.orientation.z = qz
           p.pose.orientation.w = qw
           path_msg.poses.append(p)
       return self.controller(path_msg, speed)
       # QUESTION 1.2 ENDS


       # Add to the writeup: We first use ArenaNode.path_message but the test show it did not preserve the yaw, so we build the path ourself
