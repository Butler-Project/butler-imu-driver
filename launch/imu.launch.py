from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/imu',
        description='Serial port device path'
    )

    ekf_rate_arg = DeclareLaunchArgument(
        'ekf_rate',
        default_value='100.0',
        description='EKF and gravity publish rate (Hz)'
    )

    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='imu_link',
        description='Frame ID for IMU data'
    )
    
    linear_accel_stddev_arg = DeclareLaunchArgument(
        'linear_acceleration_stddev',
        default_value='0.01',
        description='Linear acceleration standard deviation'
    )
    
    angular_vel_stddev_arg = DeclareLaunchArgument(
        'angular_velocity_stddev',
        default_value='0.001',
        description='Angular velocity standard deviation'
    )
    
    orientation_stddev_arg = DeclareLaunchArgument(
        'orientation_stddev',
        default_value='0.001',
        description='Orientation standard deviation'
    )

    return LaunchDescription([
        serial_port_arg,
        ekf_rate_arg,
        frame_id_arg,
        linear_accel_stddev_arg,
        angular_vel_stddev_arg,
        orientation_stddev_arg,
        Node(
            package='imu_driver_node',
            executable='imu_node',
            name='imu_driver_node',
            output='screen',
            parameters=[
                {'serial_port': LaunchConfiguration('serial_port')},
                {'ekf_rate': LaunchConfiguration('ekf_rate')},
                {'frame_id': LaunchConfiguration('frame_id')},
                {'linear_acceleration_stddev': LaunchConfiguration('linear_acceleration_stddev')},
                {'angular_velocity_stddev': LaunchConfiguration('angular_velocity_stddev')},
                {'orientation_stddev': LaunchConfiguration('orientation_stddev')}
            ]
        )
    ])
