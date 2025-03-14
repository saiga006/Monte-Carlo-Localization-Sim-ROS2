#!/usr/bin/env python3

import rclpy
from threading import Thread
from rclpy.time import Time
from rclpy.node import Node
from std_msgs.msg import Header
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from nav2_msgs.msg import ParticleCloud
from nav2_msgs.msg import Particle as Nav2Particle
from rclpy.duration import Duration
import math
import time
import numpy as np
import tf_transformations
from random import gauss
from .occupancy_field import OccupancyField
from .helper_functions import TFHelper
from .helper_functions import draw_random_sample as do_random_sample

from rclpy.qos import qos_profile_sensor_data

class Particle(object):
    """ Represents a hypothesis (particle) of the robot's pose consisting of x,y and theta (yaw)
        Attributes:
            x: the x-coordinate of the hypothesis relative to the map frame
            y: the y-coordinate of the hypothesis relative to the map frame
            theta: the yaw of the hypothesis relative to the map frame
            w: the particle weight 
    """

    def __init__(self,x=0.0,y=0.0,theta=0.0,w=1.0):
        """ Construct a new Particle

            x: the x-coordinate of the hypothesis relative to the map frame
            y: the y-coordinate of the hypothesis relative to the map frame
            theta: the yaw of the hypothesis relative to the map frame
            w: the particle weight"""
        self.w = w
        self.theta = theta
        self.x = x
        self.y = y

    def __eq__(self, other):
        return self.w == other.w

    def __lt__(self, other):
        return self.w < other.w

    def as_pose(self):
        """ A helper function to convert a particle to a geometry_msgs/Pose message """
        orientation_tuple = tf_transformations.quaternion_from_euler(0,0,self.theta)
        return Pose(position=Point(x=self.x,y=self.y,z=0.0), orientation=Quaternion(x=orientation_tuple[0], y=orientation_tuple[1], z=orientation_tuple[2], w=orientation_tuple[3]))

class ParticleFilter(Node):
    """ The class that represents a Particle Filter ROS Node
        Attributes list:
            base_frame: the name of the robot base coordinate frame (should be "base_footprint" for most robots)
            map_frame: the name of the map coordinate frame (should be "map" in most cases)
            odom_frame: the name of the odometry coordinate frame (should be "odom" in most cases)
            scan_topic: the name of the scan topic to listen to (should be "scan" in most cases)
            n_particles: the number of particles in the filter
            d_thresh: the amount of linear movement before triggering a filter update
            a_thresh: the amount of angular movement before triggering a filter update
            particle_pub: a publisher for the particle cloud
            laser_subscriber: listens for new scan data on topic self.scan_topic
            scan_to_process: the scan that our run_loop should process next
            occupancy_field: this helper class allows you to query the map for distance to closest obstacle
            transform_helper: this helps with various transform operations (abstracting away the tf2 module)
            particle_cloud: a list of particles representing a probability distribution over robot poses
            current_odom_xy_theta: the pose of the robot in the odometry frame when the last filter update was performed.
                                   The pose is expressed as a list [x,y,theta] (where theta is the yaw)
            thread: this thread runs your main loop
    """
    def __init__(self):
        super().__init__('pf')
        self.base_frame = "base_link"   # the frame of the robot base
        self.map_frame = "map"          # the name of the map coordinate frame
        self.odom_frame = "odom"        # the name of the odometry coordinate frame
        self.scan_topic = "scan"        # the topic where we will get laser scans from 

        self.n_particles = 300          # the number of particles to use

        self.d_thresh = 0.2             # the amount of linear movement before performing an update
        self.a_thresh = math.pi/6       # the amount of angular movement before performing an update

        self.initial_uncertainty_xy = 1       # Amplitute factor of initial x and y uncertainty
        self.initial_uncertainty_theta = 0.5  # Amplitude factor of initial theta uncertainty
        self.n_particles_average = 20          # Number of particles to average for pose update
        self.linear_var_thresh = 0.05           # Maximum confidence along x/y (meters)
        self.angular_var_thresh = 0.2          # Maximum confidence along theta (radians)
        self.variance_scale = 0.15             # Scaling term for variance effect on resampling
        # TODO: to check if these constants are needed
        # self.resample_noise_xy = 0.1          # Amplitude factor of resample x and y noise
        # self.resample_noise_theta = 0.1       # Amplitude factor of resample theta noise

        # pose_listener responds to selection of a new approximate robot location (for instance using rviz)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.update_initial_pose, 10)

        # TODO: check if this is needed ?
        # publish the current particle cloud.  This enables viewing particles in rviz.
        self.particle_pub = self.create_publisher(ParticleCloud, "particle_cloud", qos_profile_sensor_data)

        #TODO: check if this is needed ?
        # publish the current particle cloud.  This enables viewing particles in rviz.
        #self.particle_pub = self.create_publisher("particlecloud", PoseArray, queue_size=10)
        # publish custom particle array message type
        #self.particle_viz_pub = self.create_publisher("weighted_particlecloud", ParticleArray, queue_size=10)

        # laser_subscriber listens for data from the lidar
        self.create_subscription(LaserScan, self.scan_topic, self.scan_received, 10)

        # this is used to keep track of the timestamps coming from bag files
        # knowing this information helps us set the timestamp of our map -> odom
        # transform correctly 
        #TODO: check if this needed ?
        self.last_scan_timestamp = None
        # this is the current scan that our run_loop should process
        self.scan_to_process = None
        # your particle cloud will go here
        self.particle_cloud = []

        self.current_odom_xy_theta = []

        self.occupancy_field = OccupancyField(self)
        self.transform_helper = TFHelper(self)

        # we are using a thread to work around single threaded execution bottleneck
        thread = Thread(target=self.loop_wrapper)
        thread.start()
        self.transform_update_timer = self.create_timer(0.05, self.pub_latest_transform)
    
    # TODO: check if this is needed ?
    def pub_latest_transform(self):
        """ This function takes care of sending out the map to odom transform """
        if self.last_scan_timestamp is None:
            return
        postdated_timestamp = Time.from_msg(self.last_scan_timestamp) + Duration(seconds=0.1)
        #self.transform_helper.send_last_map_to_odom_transform(self.map_frame, self.odom_frame, postdated_timestamp)

    def loop_wrapper(self):
        """ This function takes care of calling the run_loop function repeatedly.
            We are using a separate thread to run the loop_wrapper to work around
            issues with single threaded executors in ROS2 """
        while True:
            self.run_loop()
            time.sleep(0.1)

    def run_loop(self):
        """ This is the main run_loop of our particle filter.  It checks to see if
            any scans are ready and to be processed and will call several helper
            functions to complete the processing.
        """
        if self.scan_to_process is None:
            return
        msg = self.scan_to_process

        (new_pose, delta_t) = self.transform_helper.get_matching_odom_pose(self.odom_frame,
                                                                           self.base_frame,
                                                                           msg.header.stamp)
        if new_pose is None:
            # we were unable to get the pose of the robot corresponding to the scan timestamp
            if delta_t is not None and delta_t < Duration(seconds=0.0):
                # we will never get this transform, since it is before our oldest one
                self.scan_to_process = None
            return
        
        (r, theta) = self.transform_helper.convert_scan_to_polar_in_robot_frame(msg, self.base_frame)
        print("r[0]={0}, theta[0]={1}".format(r[0], theta[0]))
        # clear the current scan so that we can process the next one
        self.scan_to_process = None

        self.odom_pose = new_pose
        new_odom_xy_theta = self.transform_helper.convert_pose_to_xy_and_theta(self.odom_pose)
        print("x: {0}, y: {1}, yaw: {2}".format(*new_odom_xy_theta))

        if not self.current_odom_xy_theta:
            self.current_odom_xy_theta = new_odom_xy_theta
        elif not self.particle_cloud:
            # now that we have all of the necessary transforms we can update the particle cloud
            self.initialize_particle_cloud(msg.header.stamp)
        elif self.moved_far_enough_to_update(new_odom_xy_theta):
            # we have moved far enough to do an update!
            self.update_particles_with_odom()    # update based on odometry
            self.update_particles_with_laser(r, theta)   # update based on laser scan
            self.update_robot_pose()                # update robot's pose based on particles
            self.resample_particles()               # resample particles to focus on areas of high density
        # publish particles (so things like rviz can see them)
        self.publish_particles(msg.header.stamp)

    def moved_far_enough_to_update(self, new_odom_xy_theta):
        return math.fabs(new_odom_xy_theta[0] - self.current_odom_xy_theta[0]) > self.d_thresh or \
               math.fabs(new_odom_xy_theta[1] - self.current_odom_xy_theta[1]) > self.d_thresh or \
               math.fabs(new_odom_xy_theta[2] - self.current_odom_xy_theta[2]) > self.a_thresh


    def update_initial_pose(self, msg):
        """ Callback function to handle re-initializing the particle filter based on a pose estimate.
            These pose estimates could be generated from the rviz GUI or from another node """
        xy_theta = self.transform_helper.convert_pose_to_xy_and_theta(msg.pose.pose)
        self.initialize_particle_cloud(msg.header.stamp, xy_theta)

    def publish_particles(self, timestamp):
        """ function to publish particle poses and weights to RViz for visualisation """
        msg = ParticleCloud()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = timestamp
        for p in self.particle_cloud:
            msg.particles.append(Nav2Particle(pose=p.as_pose(), weight=p.w))
        self.particle_pub.publish(msg)

    def scan_received(self, msg):
        self.last_scan_timestamp = msg.header.stamp
        # we throw away scans until we are done processing the previous scan
        # self.scan_to_process is set to None in the run_loop 
        if self.scan_to_process is None:
            self.scan_to_process = msg

    def initialize_particle_cloud(self, timestamp, xy_theta=None):
        """ Initialize the particle cloud.
            Arguments
            xy_theta: a triple consisting of the mean x, y, and theta (yaw) to initialize the
                      particle cloud around.  If this input is omitted, the odometry will be used """
        if xy_theta is None:
            xy_theta = self.transform_helper.convert_pose_to_xy_and_theta(self.odom_pose)
        self.particle_cloud = []
        for i in range(self.n_particles):
            noise = (np.random.randn(3)*self.initial_uncertainty_xy)
            noise[2] = np.random.randn()*self.initial_uncertainty_theta
            new_pose = np.array(xy_theta) + noise
            new_particle = Particle(*new_pose)
            self.particle_cloud.append(new_particle)

        self.normalize_particles()
        #TODO: check if this is required ?
        #self.update_robot_pose()

    def normalize_particles(self):
        """ Make sure the particle weights define a valid probability distribution"""
        cumulative_weight = 0

        # Compute cumulative weight
        for p in self.particle_cloud:
            cumulative_weight += p.w

        # Normalize weights
        for p in self.particle_cloud:
            p.w = p.w/cumulative_weight

    def update_robot_pose(self):
        """ Update the estimate of the robot's pose given the updated particles.
            There are two logical methods for this:(1): compute the mean pose
            (2): compute the most likely pose (i.e. the mode of the distribution)
            Our implementation averages a couple of the best particles to update the pose"""
        # first make sure that the particle weights are normalized
        self.normalize_particles()

        sum_x, sum_y, sum_theta = 0, 0, 0

        # sort our particles by weight
        best_particles = sorted(self.particle_cloud)
        # take the top particles with the highest weights
        best_particles = best_particles[-self.n_particles_average:]
        # find the average of this subset
        for p in best_particles:
            sum_x += p.x
            sum_y += p.y
            sum_theta += p.theta

        # Assign the latest pose into self.robot_pose as a Pose object
        self.robot_pose = self.transform_helper.convert_xy_and_theta_to_pose(
                sum_x/self.n_particles_average,
                sum_y/self.n_particles_average,
                sum_theta/self.n_particles_average)
        
        if hasattr(self, 'odom_pose'):
            #pass TODO: check if this is really needed ?
            self.transform_helper.fix_map_to_odom_transform(self.robot_pose,
                                                            self.odom_pose)
        else:
            self.get_logger().warn("Can't set map->odom transform since no odom data received")

    def update_particles_with_odom(self):
        """ Update the particles using the newly given odometry pose.
            The function computes the value delta which is a tuple (x,y,theta)
            that indicates the change in position and angle between the odometry
            when the particles were last updated and the current odometry.
        """
        new_odom_xy_theta = self.transform_helper.convert_pose_to_xy_and_theta(self.odom_pose)
        # compute the change in x,y,theta since our last update
        if self.current_odom_xy_theta:
            old_odom_xy_theta = self.current_odom_xy_theta
            delta = (new_odom_xy_theta[0] - self.current_odom_xy_theta[0],
                     new_odom_xy_theta[1] - self.current_odom_xy_theta[1],
                     new_odom_xy_theta[2] - self.current_odom_xy_theta[2])# COUNTERCLOCKWISE

            self.current_odom_xy_theta = new_odom_xy_theta
        else:
            self.current_odom_xy_theta = new_odom_xy_theta
            return

        # update particles using delta
        r = math.sqrt(delta[0]**2 + delta[1]**2)
        # TODO: check if this odometry update makes sense, or we need to adapt to a velocity motion model?
        for particle in self.particle_cloud:
            particle.x += r*math.cos(particle.theta)
            particle.y += r*math.sin(particle.theta)
            particle.theta += delta[2]

    def resample_particles(self):
        """ Resample the particles according to the new particle weights.
            The weights stored with each particle should define the probability that a particular
            particle is selected in the resampling step. 
        """
        xs, ys, thetas, weights = [],[],[],[]

        # Make a list of particle stats for draw_random_sample to use
        for p in self.particle_cloud:
            xs.append(p.x)
            ys.append(p.y)
            thetas.append(p.theta)
            weights.append(p.w)

        # Throw out some particles
        self.particle_cloud = do_random_sample(self.particle_cloud,
            weights, self.n_particles)

        # Compute variance of particles
        x_var = np.var(xs)
        y_var = np.var(ys)
        theta_var = np.var(weights)

         # Set a threshold for minimum linear and angular variance
         # This prevents our filter from becoming "overconfident" in the estimate
        if x_var < self.linear_var_thresh:
            x_var = self.linear_var_thresh

        if y_var < self.linear_var_thresh:
            y_var = self.linear_var_thresh
        
        if theta_var < self.angular_var_thresh:
            theta_var = self.angular_var_thresh

        # Inject some noise into the new cloud based on current variance
        for p in self.particle_cloud:
            noise = np.random.randn(3)
            p.x += noise[0] * x_var * self.variance_scale
            p.y += noise[1] * y_var * self.variance_scale
            p.theta += noise[2] * theta_var * self.variance_scale
        # make sure the distribution is normalized
        self.normalize_particles()

    def update_particles_with_laser(self, ranges, angles):
        """ Updates the particle weights in response to the scan data
            r: the distance readings to obstacles
            theta: the angle relative to the robot frame for each corresponding reading 
        """
        for p in self.particle_cloud:
                # Compute delta to x,y coords in map frame of each lidar point assuming
                # lidar is centered at the base_link
                # TODO: Account for the offset between the lidar and the base_link
                dxs = np.array(ranges) * np.cos(angles + p.theta)
                dys = np.array(ranges) * np.sin(angles + p.theta)

                # Initialize total distance to 0
                d = 0
                # Initialize number of valid points
                valid_pts = len(dxs)

                for dx,dy in zip(dxs, dys):
                    # Ignore points with invalid ranges
                    if dx == 0 and dy == 0:
                        continue
                    if np.isinf(dx) or np.isinf(dy):
                        continue
                    # Apply delta
                    x = p.x + dx
                    y = p.y + dy

                    # Find nearest point to each lidar point according to map
                    dist = self.occupancy_field.get_closest_obstacle_distance(x, y)
                    # Check to make sure lidar point is actually on the map
                    if not np.isnan(dist):
                        d += dist
                    else:
                        valid_pts -= 1

                # If there aren't enough valid points for the particle, assume that it's
                # not good
                # TODO: Add a ROS param threshold for this
                if valid_pts < 10:
                    p.w = 0
                else:
                    # Update particle weight based on inverse of average squared difference
                    if d != 0:
                        p.w = 1 / ((d ** 2)/valid_pts)
                    else:
                        # If difference is exactly 0, something's likely wrong
                        self.get_logger().warn("Computed difference between particle projection and lidar scan is exactly 0")
                        
        self.normalize_particles()

def main(args=None):
    rclpy.init()
    n = ParticleFilter()
    rclpy.spin(n)
    rclpy.shutdown()

if __name__ == '__main__':
    main()