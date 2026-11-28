import rclpy
from rclpy.node import Node

import numpy as np
import tf_transformations
from rclpy.node import Node
from nav_msgs.msg import Odometry
from lab04_pkg.probabilistic_models import (
    sample_velocity_motion_model,
    landmark_range_bearing_model,
    velocity_mm_simpy,
    landmark_sm_simpy
)

from landmark_msgs.msg import LandmarkArray
from lab04_pkg.utils import residual
from lab04_pkg.ekf import RobotEKF

seed = 42
np.random.seed(seed)
        

class ekfNode(Node):

    def __init__(self):

        super().__init__('ekfNode')

        self.declare_parameter('pose', [0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('sigma', [0.1, 0.1, 0.05, 0.1, 0.1])
        self.declare_parameter('std_lin_vel', 0.08)
        self.declare_parameter('std_ang_vel', 1.0)
        self.declare_parameter('std_range', 0.1)
        self.declare_parameter('std_bearing', 1.0)
        pose = self.get_parameter('pose').get_parameter_value().double_array_value
        sigma = self.get_parameter('sigma').get_parameter_value().double_array_value
        std_lin_vel = self.get_parameter('std_lin_vel').get_parameter_value().double_value
        std_ang_vel = self.get_parameter('std_ang_vel').get_parameter_value().double_value
        std_range = self.get_parameter('std_range').get_parameter_value().double_value
        std_bearing = self.get_parameter('std_bearing').get_parameter_value().double_value
        

        #data
        self.u = np.array([0.0, 1e-6])
        (self.ekf, self.sigma_u, self.sigma_z, self.Q_landm, self.eval_Ht) = self.constructor(pose, sigma, std_lin_vel, std_ang_vel, std_range, std_bearing)

        self.declare_parameter('landmarksid', [0])
        self.landmarksid = self.get_parameter('landmarksid').get_parameter_value().integer_array_value

        self.declare_parameter('landmarksx', [0.0])
        self.landmarksx = self.get_parameter('landmarksx').get_parameter_value().double_array_value

        self.declare_parameter('landmarksy', [0.0])
        self.landmarksy = self.get_parameter('landmarksy').get_parameter_value().double_array_value

        self.landmarks_dict = {
        int(l_id): [x, y]
        for l_id, x, y in zip(self.landmarksid, self.landmarksx, self.landmarksy)}

        self.declare_parameter('landmark_topic', 'landmarks')
        self.landmark_topic = self.get_parameter('landmark_topic').get_parameter_value().string_value
        
        # connections
        self.odom_subscription = self.create_subscription(Odometry, 'odom', self.Odomcallback, 10)
        self.landmark_subscription = self.create_subscription(LandmarkArray, self.landmark_topic, self.LandmarkCallback, 10)
        self.publisher = self.create_publisher(Odometry, 'ekf', 10)

        #timer
        self.timer_period = 0.05
        self.timer = self.create_timer(self.timer_period, self.timer_callback)


    def constructor(self, pose, sigma, std_lin_vel, std_ang_vel, std_range, std_bearing):

        #probabiistic model paramters
        dim_x = 3
        dim_u = 2

        #noise parameters for velocity motion model
<<<<<<< HEAD
        std_lin_vel = std_lin_vel
        std_ang_vel = np.deg2rad(std_ang_vel)
=======
        std_lin_vel = 0.08 #[m/s]
        std_ang_vel = np.deg2rad(1.0)#[rad/s]
>>>>>>> 8d9e0d06154f2330cabae39a0670579e98bb3b0f
        sigma_u = np.array([std_lin_vel, std_ang_vel])
        Mt = np.diag([std_lin_vel**2, std_ang_vel**2])

        # Velocity motion model
        eval_gux = sample_velocity_motion_model
        _, eval_Gt, eval_Vt = velocity_mm_simpy()
        
        
        # Define noise params and Q for landmark sensor model
<<<<<<< HEAD
        std_range = std_range
        std_bearing = np.deg2rad(std_bearing)
=======
        std_range = 0.1   #[m]
        std_bearing = np.deg2rad(1.0) #[rad]
>>>>>>> 8d9e0d06154f2330cabae39a0670579e98bb3b0f
        sigma_z = np.array([std_range, std_bearing])
        Q_landm = np.diag([std_range**2, std_bearing**2])

        # Define H Jacobian function
        _, eval_Ht = landmark_sm_simpy()

        ekf = RobotEKF(dim_x=dim_x, dim_u=dim_u, eval_gux=eval_gux, eval_Gt=eval_Gt, eval_Vt=eval_Vt)

<<<<<<< HEAD
        ekf.mu = np.array(pose)  # x, y, theta
        ekf.Sigma = np.diag(sigma) #0.1 0.1 0.05

=======
        ekf.mu = np.array([2.0, 0.5, 0.0])  # x, y, theta
        ekf.Sigma = np.diag([0.01, 0.01, 0.05])
    
>>>>>>> 8d9e0d06154f2330cabae39a0670579e98bb3b0f
        ekf.Mt = Mt

        return ekf, sigma_u, sigma_z, Q_landm, eval_Ht
        
    def timer_callback(self):
        self.ekf.predict(self.u, self.sigma_u, g_extra_args=(self.timer_period,))

    def Odomcallback(self, msg):
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        if abs(w) < 1e-6:
            w = 1e-6  # Set a small non-zero value for w to avoid division by zero
        self.u = np.array([v,w])

    def LandmarkCallback(self, msg):
        for landmark in msg.landmarks:
            z = np.array([landmark.range, landmark.bearing])
            landmarkid = landmark.id
            if landmarkid in self.landmarks_dict:
                self.ekf.update(
                                z,
                                eval_hx=landmark_range_bearing_model,
                                eval_Ht=self.eval_Ht, Qt=self.Q_landm,
                                Ht_args=(*self.ekf.mu, *self.landmarks_dict[landmarkid]),
                                hx_args=(self.ekf.mu, self.landmarks_dict[landmarkid], self.sigma_z),
                                residual = residual,
                                angle_idx = 1)
        self.ekfOdometry()

    def ekfOdometry(self):

        odom_msg = Odometry()

        odom_msg.header.stamp = self.get_clock().now().to_msg()  # Timestamp corrente
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position.x = float(self.ekf.mu[0])
        odom_msg.pose.pose.position.y = float(self.ekf.mu[1])
        odom_msg.pose.pose.position.z = 0.0  # Essendo un EKF 2D, z è zero

        q = tf_transformations.quaternion_from_euler(0.0, 0.0, float(self.ekf.mu[2]))
        odom_msg.pose.pose.orientation.x = q[0]
        odom_msg.pose.pose.orientation.y = q[1]
        odom_msg.pose.pose.orientation.z = q[2]
        odom_msg.pose.pose.orientation.w = q[3]

        self.publisher.publish(odom_msg)


def main(args = None):
    rclpy.init(args=args)
    node = ekfNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

    