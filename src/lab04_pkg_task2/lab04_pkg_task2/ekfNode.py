import rclpy
import numpy as np
import tf_transformations
from rclpy.node import Node
from nav_msgs.msg import Odometry
from lab04_pkg_task2.probabilistic_models import (
    landmark_sm_simpy_5d,
    landmark_range_bearing_model,
    velocity_mm_simpy_5d,
    sample_velocity_motion_model_5d,
    imu_sm_simpy_5d,
    odom_sm_simpy_5d,
    imu_model,
    encoder_model
)
from sensor_msgs.msg import Imu
from landmark_msgs.msg import LandmarkArray
from lab04_pkg_task2.utils import residual
from lab04_pkg_task2.ekf import RobotEKF

seed = 42
np.random.seed(seed)
        

class ekfNode(Node):

    def __init__(self):

        super().__init__('ekfNode')
        self.declare_parameter('pose', [0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('sigma', [0.1, 0.1, 0.05, 0.1, 0.1])
        self.declare_parameter('std_lin_vel', 0.08)
        self.declare_parameter('ang_vel', 1.0)
        self.declare_parameter('std_range', 0.1)
        self.declare_parameter('bearing', 1.0)
        self.declare_parameter('w_imu', 2.0)
        self.declare_parameter('omom_v', 0.02)
        self.declare_parameter('omom_w', 0.5)
        pose = self.get_parameter('pose').get_parameter_value().double_array_value
        sigma = self.get_parameter('sigma').get_parameter_value().double_array_value
        std_lin_vel = self.get_parameter('std_lin_vel').get_parameter_value().double_value
        ang_vel = self.get_parameter('ang_vel').get_parameter_value().double_value
        std_range = self.get_parameter('std_range').get_parameter_value().double_value
        bearing = self.get_parameter('bearing').get_parameter_value().double_value
        w_imu = self.get_parameter('w_imu').get_parameter_value().double_value
        omom_v = self.get_parameter('omom_v').get_parameter_value().double_value
        omom_w = self.get_parameter('omom_w').get_parameter_value().double_value
        #data
        self.u = np.array([0.0, 1e-6])
        (self.ekf,
        self.sigma_u,
        self.sigma_z,
        self.sigma_odom,
        self.sigma_imu,
        self.eval_Ht_landm,
        self.eval_Ht_imu,
        self.eval_Ht_odom,
        self.Q_landm,
        self.Q_odom,
        self.Q_imu)= self.constructor(pose, sigma, std_lin_vel, ang_vel, std_range, bearing, w_imu, omom_v, omom_w)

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
        self.imu_subscription = self.create_subscription(Imu, 'imu', self.ImuCallback, 10)
        self.landmark_subscription = self.create_subscription(LandmarkArray, self.landmark_topic, self.LandmarkCallback, 10)
        self.publisher = self.create_publisher(Odometry, 'ekf', 10)

        #timer
        self.timer_period = 0.05
        self.timer = self.create_timer(self.timer_period, self.timer_callback)


    def constructor(self, pose, sigma, std_lin_vel, ang_vel, std_range, bearing, w_imu, omom_v, omom_w):

        #probabiistic model paramters
        dim_x = 5
        # Velocity motion model params
        dim_u = 2

        
        # motion model
        std_lin_vel = std_lin_vel
        std_ang_vel = np.deg2rad(ang_vel)
        sigma_u = np.array([std_lin_vel, std_ang_vel])
        Mt = np.diag([std_lin_vel**2, std_ang_vel**2])
        eval_gux = sample_velocity_motion_model_5d
        _, eval_Gt, eval_Vt = velocity_mm_simpy_5d()
        
        # landmark model
        std_range = std_range
        std_bearing = np.deg2rad(bearing)
        sigma_z = np.array([std_range, std_bearing])
        Q_landm = np.diag([std_range**2, std_bearing**2])
        _, eval_Ht_landm = landmark_sm_simpy_5d()

        #odom model
        std_omom_v = omom_v
        std_omom_w = np.deg2rad(omom_w)
        sigma_odom = np.array([std_omom_v, std_omom_w])
        Q_odom = np.diag([std_omom_v**2, std_omom_w**2])
        _, eval_Ht_odom = odom_sm_simpy_5d()

        #imu model
        std_w_imu = np.deg2rad(w_imu)
        sigma_imu = std_w_imu
        Q_imu = np.array([[std_w_imu**2]])        
        _, eval_Ht_imu = imu_sm_simpy_5d()
        

        ekf = RobotEKF(dim_x=dim_x, dim_u=dim_u, eval_gux=eval_gux, eval_Gt=eval_Gt, eval_Vt=eval_Vt)
        ekf.mu = np.array(pose)  # x, y, theta, v, w
        ekf.Sigma = np.diag(sigma) #0.1 0.1 0.05
        ekf.Mt = Mt

        return ekf, sigma_u, sigma_z, sigma_odom, sigma_imu, eval_Ht_landm, eval_Ht_imu, eval_Ht_odom, Q_landm, Q_odom, Q_imu
        
    def timer_callback(self):
       if abs(self.ekf.mu[4]) < 1e-4:  #zero division protection
            self.ekf.mu[4] = 1e-4 if self.ekf.mu[4] >= 0 else -1e-4
       self.ekf.predict(self.u, self.sigma_u, g_extra_args=(self.timer_period,))


    def Odomcallback(self, msg):
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        if abs(w) < 1e-6:
            w = 1e-6  # Set a small non-zero value for w to avoid division by zero
        self.u = np.array([v,w])

        # Update encoder
        z_odom = np.array([v, w])
        self.ekf.update(
            z_odom,
            eval_hx=encoder_model,
            eval_Ht=self.eval_Ht_odom,
            Qt=self.Q_odom,
            Ht_args=(*self.ekf.mu,), hx_args=(self.ekf.mu, self.sigma_odom),
            residual=residual
        )
        self.ekfOdometry()


    def ImuCallback(self, msg):
        w_imu = msg.angular_velocity.z
        
        # Update IMU
        z_imu = np.array([w_imu])
        self.ekf.update(
            z_imu,
            eval_hx=imu_model,
            eval_Ht=self.eval_Ht_imu,
            Qt=self.Q_imu,
            Ht_args=(*self.ekf.mu,), hx_args=(self.ekf.mu, self.sigma_imu),
            residual=residual
        )
        self.ekfOdometry()

    def LandmarkCallback(self, msg):
        for landmark in msg.landmarks:
            z = np.array([landmark.range, landmark.bearing])
            landmarkid = landmark.id
            if landmarkid in self.landmarks_dict:
                self.ekf.update(
                    z,
                    eval_hx=landmark_range_bearing_model,
                    eval_Ht=self.eval_Ht_landm,
                    Qt=self.Q_landm,
                    Ht_args=(*self.ekf.mu, *self.landmarks_dict[landmarkid]),
                    hx_args=(self.ekf.mu, self.landmarks_dict[landmarkid], self.sigma_z),
                    residual = residual,
                    angle_idx = 1
                    )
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

    