#!/usr/bin/env python3

import rclpy
from threading import Thread
from rclpy.time import Time
from rclpy.node import Node
from std_msgs.msg import Header
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
import sensor_msgs_py.point_cloud2 as pc2
from geometry_msgs.msg import PoseWithCovarianceStamped, Pose, Point, Quaternion
from geometry_msgs.msg import Pose, PoseStamped
from nav2_msgs.msg import ParticleCloud
from nav2_msgs.msg import Particle as Nav2Particle
from geometry_msgs.msg import Twist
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
        self.low_weight_count = 0       # the number of consecutive updates with low weights
        self.n_particles = 1000             # the number of particles to use
        self.d_thresh = 0.000             # the amount of linear movement before performing an update
        self.a_thresh = 0.000       # the amount of angular movement before performing an update
        self.base_pose = Pose()
        self.get_logger().info(f"Base pose: {self.base_pose}")
        self.initial_uncertainty_xy = 1       # Amplitute factor of initial x and y uncertainty
        self.initial_uncertainty_theta = 0.5  # Amplitude factor of initial theta uncertainty
        self.n_particles_average = 20          # Number of particles to average for pose update
        self.linear_var_thresh = 0.05           # Maximum confidence along x/y (meters)
        self.angular_var_thresh = 0.5          # Increase threshold for angular variance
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
        # velocity subscriber listens to data posted in the cmd_vel using teleop commands
        self.laser_points_pub = self.create_publisher(PointCloud2, 'transformed_laser_points', 10)
        # velocity subscriber listens to data posted in the cmd_vel using teleop commands
        self.cmd_vel_subscription = self.create_subscription(Twist,'/cmd_vel',self.vel_change_callback,10)
        self.base_pose_pub = self.create_publisher(PoseStamped, 'base_pose', 10)

        # this is used to keep track of the timestamps coming from bag files
        # knowing this information helps us set the timestamp of our map -> odom
        # transform correctly 
        #TODO: check if this needed ?
        self.last_scan_timestamp = None
        # this is the current scan that our run_loop should process
        self.scan_to_process = None
        self.latest_vx = 0
        self.latest_vy = 0
        self.latest_omega = 0
        self.latest_cmd_time = None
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


    def convert_scan_to_polar_with_transform(self, msg, base_frame, tf_buffer):
        """
        Convert the scan data to polar coordinates relative to the robot's base frame,
        applying a transform if necessary.

        Args:
            msg: LaserScan message containing ranges and angles.
            base_frame: The robot's base frame (e.g., "base_link").
            tf_buffer: A tf2_ros.Buffer object for looking up transforms.

        Returns:
            A tuple (ranges, angles) where:
                - ranges: List of distances to obstacles.
                - angles: List of angles (in radians) relative to the robot's frame.
        """
        try:
            # Lookup the transform from the laser frame to the robot's base frame
            transform = tf_buffer.lookup_transform(base_frame, msg.header.frame_id, Time())
        except Exception as e:
            raise RuntimeError(f"Failed to lookup transform: {e}")

        # Extract ranges from the LaserScan message and create a copy to modify
        ranges = np.array(msg.ranges)
        transformed_ranges = np.copy(ranges)

        # Generate angles for each laser scan point
        num_points = len(ranges)
        angles = np.linspace(msg.angle_min, msg.angle_max, num_points)
        transformed_angles = np.copy(angles)

        """# Create a mask for valid range values (not inf or nan)
        valid_mask = np.isfinite(ranges)
        
        if np.any(valid_mask):
            # Convert valid polar coordinates to Cartesian in the laser frame
            x_laser = ranges[valid_mask] * np.cos(angles[valid_mask])
            y_laser = ranges[valid_mask] * np.sin(angles[valid_mask])
            
            # Extract transformation components
            trans_x = transform.transform.translation.x
            trans_y = transform.transform.translation.y
            
            quaternion = (
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            )
            _, _, yaw = tf_transformations.euler_from_quaternion(quaternion)
            
            # Apply 2D transformation (rotation + translation)
            cos_yaw = np.cos(yaw)
            sin_yaw = np.sin(yaw)
            
            x_base = x_laser * cos_yaw - y_laser * sin_yaw + trans_x
            y_base = x_laser * sin_yaw + y_laser * cos_yaw + trans_y
            
            # Convert back to polar coordinates
            transformed_ranges[valid_mask] = np.sqrt(x_base**2 + y_base**2)
            transformed_angles[valid_mask] = np.arctan2(y_base, x_base)
        
        # Normalize angles to the range [-pi, pi]
        transformed_angles = np.mod(transformed_angles + np.pi, 2 * np.pi) - np.pi
        """
        transformed_angles = np.mod(transformed_angles + np.pi, 2 * np.pi) - np.pi
        
        return transformed_ranges, transformed_angles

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
        if new_pose is not None:
            self.base_pose = new_pose
        
            # Publish the base_pose as a PoseStamped message
            pose_stamped = PoseStamped()
            pose_stamped.header.stamp = self.get_clock().now().to_msg()
            pose_stamped.header.frame_id = self.map_frame  # Use the appropriate frame (e.g., "map" or "odom")
            pose_stamped.pose = self.base_pose
            self.base_pose_pub.publish(pose_stamped)
        else:
            # we were unable to get the pose of the robot corresponding to the scan timestamp
            if delta_t is not None and delta_t < Duration(seconds=0.0):
                # we will never get this transform, since it is before our oldest one
                self.scan_to_process = None
            return
        
        (r, theta) = self.convert_scan_to_polar_with_transform(msg, self.base_frame, self.transform_helper.tf_buffer)
        print(f"Ranges: {r}")
        print(f"Angles: {theta}")
        print("r[0]={0}, theta[0]={1}".format(r[0], theta[0]))
        for i, (range_value, angle) in enumerate(zip(r, theta)):
            self.get_logger().info(f"Laser {i}: Range={range_value:.2f}, Angle={math.degrees(angle):.2f}")
        self.publish_transformed_laser_points(r, theta, msg.header.stamp)
        
        #(r, theta) = self.convert_scan_to_polar_with_transform(msg, self.map_frame, self.transform_helper.tf_buffer)
        # clear the current scan so that we can process the next one
        self.scan_to_process = None
        self.base_pose = Pose()
        """self.odom_pose = new_pose
        new_odom_xy_theta = self.transform_helper.convert_pose_to_xy_and_theta(self.odom_pose)
        print("x: {0}, y: {1}, yaw: {2}".format(*new_odom_xy_theta))"""

        if not self.particle_cloud:
            # now that we have all of the necessary transforms we can update the particle cloud
            self.initialize_particle_cloud(msg.header.stamp)
        else:
            # we have moved far enough to do an update!
            #self.update_particles_with_odom()    # update based on odometry
            if self.latest_cmd_time is not None:
                self.update_particles_with_movement() # update based on velocity motion model
                self.update_particles_with_laser_cl(r, theta)   # update based on laser scan
                self.update_robot_pose()                # update robot's pose based on particles
                self.resample_particles()               # resample particles to focus on areas of high density
        # publish particles (so things like rviz can see them)
        self.publish_particles(msg.header.stamp)

    def likelihood_field_model(self, ranges, angles, particle):
        z_hit = 0.9
        z_rand = 0.1
        sigma_hit = 0.5
        max_range = 8.0
        log_likelihood = 0.0
        valid_points = 0

        for r, angle in zip(ranges, angles):
            if r <= 0.1 or r >= max_range or np.isinf(r):
                continue

            # Transform laser point to map frame
            x_base = r * np.cos(angle)
            y_base = r * np.sin(angle)
            x_map = particle.x + x_base * np.cos(particle.theta) - y_base * np.sin(particle.theta)
            y_map = particle.y + x_base * np.sin(particle.theta) + y_base * np.cos(particle.theta)

            # Get distance to nearest obstacle
            distance = self.occupancy_field.get_closest_obstacle_distance(x_map, y_map)
            if np.isnan(distance):
                continue
            
            local_sigma = sigma_hit
            if distance < 0.5:  # Close to an obstacle
                local_sigma = sigma_hit * 0.5

            valid_points += 1
            p_hit = np.exp(-0.5 * (distance**2) / (local_sigma**2))
            p_rand = 1.0 / max_range
            p = z_hit * p_hit + z_rand * p_rand
            log_likelihood += np.log(p + 1e-9)

        if valid_points < 20:  # Ensure enough valid points
            return -np.inf

        return log_likelihood / valid_points

    def evaluate_particle_with_ray_casting_optimized(self, actual_ranges, actual_angles, particle):
        """Optimized version with ray subsampling and adaptive step size"""
        
        # Subsample rays (use every Nth ray)
        subsample_factor = 5
        subsampled_indices = range(0, len(actual_ranges), subsample_factor)
        
        log_likelihood = 0.0
        valid_points = 0
        
        for i in subsampled_indices:
            actual_r = actual_ranges[i]
            angle = actual_angles[i]
            
            # Skip invalid readings
            if actual_r <= 0.0 or np.isinf(actual_r) or actual_r >= 8.0:
                continue
                
            ray_angle = angle + particle.theta
            ray_angle = np.mod(ray_angle + np.pi, 2 * np.pi) - np.pi
            
            # Adaptive step size (smaller steps near particle)
            expected_r = 8.0
            for r_idx, r in enumerate(np.concatenate([
                np.arange(0, 1.0, 0.05),  # Fine steps near robot
                np.arange(1.0, 8.0, 0.2)  # Coarser steps farther away
            ])):
                x = particle.x + r * np.cos(ray_angle)
                y = particle.y + r * np.sin(ray_angle)
                
                distance = self.occupancy_field.get_closest_obstacle_distance(x, y)
                
                if np.isnan(distance) or distance < 0.1:
                    expected_r = r
                    break
            
            # Compare expected and actual ranges
            range_diff = abs(actual_r - expected_r)
            
            # Use a simpler model for faster computation
            p = np.exp(-0.5 * (range_diff**2) / (0.5**2))
            
            log_likelihood += np.log(p + 1e-9)
            valid_points += 1
        
        # Scale likelihood based on number of points evaluated
        if valid_points < 20:
            return -np.inf
            
        return log_likelihood


    def simple_likelihood_field_model(self, ranges, angles, particle):
        # Remove all pattern matching code
        # Remove all debug prints
            map_resolution = self.occupancy_field.map.info.resolution
            # Use a much simpler model with larger sigma
            sigma_hit = 1.0 * map_resolution  # More forgiving
            
            # Focus only on direct endpoint matching
            # Count hits vs misses rather than computing detailed probabilities
            hit_count = 0
            miss_count = 0
            
            for r, angle in zip(ranges, angles):
                if r > 8.0 or r <= 0.0:  # Skip invalid readings
                    continue
                    
                # Project point into map
                ray_angle = angle + particle.theta
                ray_angle = np.mod(ray_angle + np.pi, 2 * np.pi) - np.pi
                x = particle.x + r * np.cos(ray_angle)
                y = particle.y + r * np.sin(ray_angle)
                
                # Get distance to nearest obstacle
                distance = self.occupancy_field.get_closest_obstacle_distance(x, y)
                
                # Simple hit/miss counting
                if not np.isnan(distance) and distance < 0.2:
                    hit_count += 1
                else:
                    miss_count += 1
                    
            # Compute simple likelihood based on hit ratio
            if hit_count + miss_count > 20:  # Minimum valid beams
                return hit_count / (hit_count + miss_count)
            else:
                return 0.001  # Low default weight
    

    def expected_range_pattern(self, particle, angle_diff):
        """
        Predict the expected difference in range measurements between consecutive laser beams.
        expected_range_pattern
        Args:
            particle: The particle position and orientation
            angle_diff: The angle difference between consecutive beams
            
        Returns:
            float: The expected difference in range measurements
        """
        max_range = 8.0
        step_size = 0.15
        
        # Cast rays at both angles
        ranges = []
        for angle in [0, angle_diff]:
            ray_angle = particle.theta + angle
            ray_angle = np.mod(ray_angle + np.pi, 2 * np.pi) - np.pi
            
            # Start at particle position
            x, y = particle.x, particle.y
            found_range = max_range
            
            # Step along ray until hitting obstacle
            for r in np.arange(0, max_range, step_size):
                x_ray = x + r * np.cos(ray_angle)
                y_ray = y + r * np.sin(ray_angle)
                
                # Check if point is near obstacle
                distance = self.occupancy_field.get_closest_obstacle_distance(x_ray, y_ray)
                if np.isnan(distance) or (distance is not None and distance < 0.1):
                    found_range = r
                    break
            
            ranges.append(found_range)
        
        # Return expected difference between the two ranges
    def publish_transformed_laser_points(self, ranges, angles, timestamp):
        """
        Publish the laser scan points transformed into the map frame as a PointCloud2 message.
        """
        # Ensure ranges and angles are iterable
        if isinstance(ranges, float):
            ranges = [ranges]
        if isinstance(angles, float):
            angles = [angles]
        
        # Get the transform from base_frame to map_frame
        try:
            transform = self.transform_helper.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, timestamp, timeout=Duration(seconds=0.1))
        except Exception as e:
            self.get_logger().error(f"Failed to get transform: {e}")
            return
        
        # Extract transform components
        trans_x = transform.transform.translation.x
        trans_y = transform.transform.translation.y
        trans_z = transform.transform.translation.z  # Get z component
        
        quaternion = (
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        )
        roll, pitch, yaw = tf_transformations.euler_from_quaternion(quaternion)
        
        # Set laser scanner height (adjust this value based on your robot)
        laser_height = 0.1  # Example height in meters
        
        points = []
        for r, angle in zip(ranges, angles):
            if r > 0.0 and r < 8.0:  # Filter valid ranges
                # Calculate point in base frame
                x_base = r * math.cos(angle)
                y_base = r * math.sin(angle)
                z_base = laser_height  # Use proper height value
                
                # Transform to map frame (3D transform)
                cos_yaw = math.cos(yaw)
                sin_yaw = math.sin(yaw)
                cos_pitch = math.cos(pitch)
                sin_pitch = math.sin(pitch)
                cos_roll = math.cos(roll)
                sin_roll = math.sin(roll)
                
                # Apply rotation matrix (simplified if you know your robot doesn't pitch/roll much)
                x_map = (x_base * cos_yaw - y_base * sin_yaw) + trans_x
                y_map = (x_base * sin_yaw + y_base * cos_yaw) + trans_y
                z_map = z_base + trans_z
                
                points.append((x_map, y_map, z_map))

        # Create PointCloud2 message with proper header
        header = Header()
        header.stamp = timestamp
        header.frame_id = self.map_frame
        
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        
        cloud_msg = pc2.create_cloud(header, fields, points)
        self.laser_points_pub.publish(cloud_msg)

    
    def update_particles_with_laser_cl(self, ranges, angles):
        """
        Updates the particle weights in response to the scan data using likelihood field model
        
        Arguments:
            ranges: the distance readings to obstacles
            angles: the angle relative to the robot frame for each corresponding reading
        """
        # Preprocess laser scan data to filter out invalid ranges
        valid_ranges = [r for r in ranges if 0.0 < r < 8.0]
        valid_angles = [angles[i] for i, r in enumerate(ranges) if 0.0 < r < 8.0]

        # Calculate likelihood for each particle
        log_weights = []
        for p in self.particle_cloud:
            log_weights.append(self.evaluate_particle_with_ray_casting_optimized(valid_ranges, valid_angles, p))
        
        # Convert log weights to regular weights and normalize
        max_log_weight = max(log_weights)
        
        if np.isinf(max_log_weight) and max_log_weight < 0:
            self.get_logger().warn("All particles have extremely low likelihood!")
            # Assign equal weights to all particles
            for p in self.particle_cloud:
                p.w = 1.0 / len(self.particle_cloud)
        else:
            # Convert from log-likelihood to weights
            for i, p in enumerate(self.particle_cloud):
                p.w = np.exp(log_weights[i] - max_log_weight)
        
        # Normalize weights
        self.normalize_particles()
        
        # Print weight distribution for debugging
        weights = [p.w for p in self.particle_cloud]
        self.get_logger().info(f"Weight distribution: Min={min(weights):.6f}, Max={max(weights):.6f}, Mean={np.mean(weights):.6f}")
        
        # Handle case where maximum weight is too low
        max_weight = max([p.w for p in self.particle_cloud])
        if max_weight < 0.01:
            self.low_weight_count += 1
        else:
            self.low_weight_count = 0
            
        # Reset if we've had too many low-weight iterations
        if self.low_weight_count > 10:
            self.get_logger().warn("Resetting particle filter due to persistent low weights")
            self.initialize_particle_cloud(self.get_clock().now().to_msg())
            self.low_weight_count = 0

    def moved_far_enough_to_update(self, new_odom_xy_theta):
        return math.fabs(new_odom_xy_theta[0] - self.current_odom_xy_theta[0]) > self.d_thresh or \
               math.fabs(new_odom_xy_theta[1] - self.current_odom_xy_theta[1]) > self.d_thresh or \
               math.fabs(new_odom_xy_theta[2] - self.current_odom_xy_theta[2]) > self.a_thresh


    def update_particles_with_movement(self):
        linear_velocity_scaling= 0.4
        angular_velocity_scaling= 0.35
        current_time = self.get_clock().now()
        dt = min((current_time - self.latest_cmd_time).nanoseconds / 1e9, 0.1) 
        if dt < 0.001:
            return
        for i in range(len(self.particle_cloud)):
            # For each particle, Add noise to velocity commands (motion model noise)
            """vx = self.latest_vx + np.random.normal(0, self.d_thresh * abs(self.latest_vx))
            vy = self.latest_vy + np.random.normal(0, self.d_thresh * abs(self.latest_vy))
            omega = self.latest_omega + np.random.normal(0, self.a_thresh * abs(self.latest_omega))
            """
            vx = (self.latest_vx + np.random.normal(0, 0.01 * abs(self.latest_vx) + 0.005))*linear_velocity_scaling
            vy = (self.latest_vy + np.random.normal(0, 0.01 * abs(self.latest_vy) + 0.005))*linear_velocity_scaling
            omega = (self.latest_omega + np.random.normal(0, 0.005 * abs(self.latest_omega) + 0.0001))*angular_velocity_scaling
            
            # Handle pure rotation case
            if abs(vx) < 1e-3 and abs(vy) < 1e-3 and abs(omega) > 1e-3:
                # Pure rotation: update only the orientation
                self.particle_cloud[i].theta += omega * dt
                self.particle_cloud[i].theta = (self.particle_cloud[i].theta + np.pi) % (2 * np.pi) - np.pi  # Normalize
                continue
            
            # Update particle pose based on velocity model
            if abs(omega) < 0.0001:
                # Linear motion model
                self.particle_cloud[i].x += (vx * np.cos(self.particle_cloud[i].theta) - 
                                        vy * np.sin(self.particle_cloud[i].theta)) * dt
                self.particle_cloud[i].y += (vx * np.sin(self.particle_cloud[i].theta) + 
                                        vy * np.cos(self.particle_cloud[i].theta)) * dt
            else:
                # Circular motion model
                self.particle_cloud[i].x += ((vx/omega) * (np.sin(self.particle_cloud[i].theta + omega*dt) - 
                                        np.sin(self.particle_cloud[i].theta)) - 
                                        (vy/omega) * (np.cos(self.particle_cloud[i].theta + omega*dt) - 
                                        np.cos(self.particle_cloud[i].theta)))
                
                self.particle_cloud[i].y += ((vx/omega) * (np.cos(self.particle_cloud[i].theta) - 
                                        np.cos(self.particle_cloud[i].theta + omega*dt)) + 
                                        (vy/omega) * (np.sin(self.particle_cloud[i].theta + omega*dt) - 
                                        np.sin(self.particle_cloud[i].theta)))
            
            # Update orientation
            self.particle_cloud[i].theta += omega * dt
            
            # Normalize angle
            self.particle_cloud[i].theta = np.mod(self.particle_cloud[i].theta + np.pi, 2 * np.pi) - np.pi
        
        # Get map dimensions
        map_width = self.occupancy_field.map.info.width * self.occupancy_field.map.info.resolution
        map_height = self.occupancy_field.map.info.height * self.occupancy_field.map.info.resolution
        origin_x = self.occupancy_field.map.info.origin.position.x
        origin_y = self.occupancy_field.map.info.origin.position.y
        
        for p in self.particle_cloud:
            # Check if particle is at or near boundary
            near_boundary = (p.x <= origin_x + 0.2 or
                            p.x >= (origin_x + map_width - 0.2) or
                            p.y <= origin_y + 0.2 or
                            p.y >= (origin_y + map_height - 0.2))
            if near_boundary:
                p.w *= 0.1  # Apply penalty but don't zero out completely
            
            # Keep particles strictly within bounds
            p.x = max(origin_x, min(origin_x + map_width, p.x))
            p.y = max(origin_y, min(origin_y + map_height, p.y))

        self.latest_cmd_time = current_time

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

    def vel_change_callback(self,msg):
        # save the latest velocity commands
        self.latest_vx = msg.linear.x
        self.latest_vy = msg.linear.y
        self.latest_omega = msg.angular.z

        # Timestamp for calculating dt
        self.latest_cmd_time = self.get_clock().now()
        if (self.latest_vx ==0 and self.latest_vy == 0 and self.latest_omega ==0):
            self.latest_cmd_time = None

    def initialize_particle_cloud(self, timestamp, xy_theta=None):
        if xy_theta is None:
            xy_theta = [self.base_pose.position.x, self.base_pose.position.y, 0.0]

        self.particle_cloud = []
        for _ in range(self.n_particles):
            x = np.random.normal(xy_theta[0], self.initial_uncertainty_xy)
            y = np.random.normal(xy_theta[1], self.initial_uncertainty_xy)
            theta = np.random.normal(xy_theta[2], self.initial_uncertainty_theta)
            self.particle_cloud.append(Particle(x, y, theta, 1.0 / self.n_particles))

        self.normalize_particles()

    def normalize_particles(self):
        """ Normalize particle weights to ensure they form a valid probability distribution. """
        total_weight = sum(p.w for p in self.particle_cloud)
        if total_weight > 0:
            for p in self.particle_cloud:
                p.w /= total_weight
        else:
            # Assign equal weights if all weights are zero
            for p in self.particle_cloud:
                p.w = 1.0 / len(self.particle_cloud)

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
            pass 
            #TODO: check if this is really needed ?
            #self.transform_helper.fix_map_to_odom_transform(self.robot_pose,
            #                                                self.odom_pose)
        else:
            self.get_logger().warn("Can't set map->odom transform since no odom data received")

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

        # Get map dimensions
        map_width = self.occupancy_field.map.info.width * self.occupancy_field.map.info.resolution
        map_height = self.occupancy_field.map.info.height * self.occupancy_field.map.info.resolution
        origin_x = self.occupancy_field.map.info.origin.position.x
        origin_y = self.occupancy_field.map.info.origin.position.y
        
         # Set a threshold for minimum linear and angular variance
         # This prevents our filter from becoming "overconfident" in the estimate
        if x_var < self.linear_var_thresh or y_var < self.linear_var_thresh or theta_var < self.angular_var_thresh:
            num_random = int(0.1 * self.n_particles)
            for _ in range(num_random):
                random_x = np.random.uniform(origin_x, origin_x + map_width)
                random_y = np.random.uniform(origin_y, origin_y + map_height)
                random_theta = np.random.uniform(-np.pi, np.pi)
                self.particle_cloud.append(Particle(random_x, random_y, random_theta, 1.0 / self.n_particles))
        else:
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
            p.theta  = np.mod(p.theta + np.pi, 2 * np.pi) - np.pi
        # make sure the distribution is normalized

        # Add random particle injection (20% of particles)
        num_random = int(0.1 * self.n_particles)
        if num_random > 0:
            # Replace some particles with random ones
            for i in range(num_random):
                # Get map dimensions
                map_width = self.occupancy_field.map.info.width * self.occupancy_field.map.info.resolution
                map_height = self.occupancy_field.map.info.height * self.occupancy_field.map.info.resolution
                origin_x = self.occupancy_field.map.info.origin.position.x
                origin_y = self.occupancy_field.map.info.origin.position.y
                
                # Generate random position within map
                random_x = origin_x + np.random.uniform(0, map_width)
                random_y = origin_y + np.random.uniform(0, map_height)
                random_theta = np.random.uniform(-np.pi, np.pi)
                
                # Replace a low-weight particle
                idx = np.argmin([p.w for p in self.particle_cloud])
                self.particle_cloud[idx] = Particle(random_x, random_y, random_theta, 1.0/self.n_particles)
        
        # Ensure orientation diversity
        theta_values = [p.theta for p in self.particle_cloud]
        theta_range = max(theta_values) - min(theta_values)

        # If orientation diversity is too low, inject some variation
        if theta_range < 0.8:  # Increased from 0.5
            best_particle = max(self.particle_cloud, key=lambda p: p.w)
            for i in range(int(0.15 * self.n_particles)):  # Increased to 15%
                idx = np.random.randint(0, len(self.particle_cloud))
                # Keep position close to best particle but vary orientation
                self.particle_cloud[idx].x = best_particle.x + np.random.normal(0, 0.2)
                self.particle_cloud[idx].y = best_particle.y + np.random.normal(0, 0.2)
                self.particle_cloud[idx].theta = np.random.uniform(-np.pi, np.pi)   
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