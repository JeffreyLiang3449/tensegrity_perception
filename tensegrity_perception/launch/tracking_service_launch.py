from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tensegrity_perception',
            executable='tracking_service',
            name='tracking_service',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('tensegrity_perception'),
                    'configs',
                    'model_params.yaml'
                ]),
                {'rod_mesh_file': PathJoinSubstitution([
                    FindPackageShare('tensegrity_perception'),
                    'mesh',
                    'Will_strut_scaled_centered.ply'
                ])},
                {'top_endcap_mesh_file': PathJoinSubstitution([
                    FindPackageShare('tensegrity_perception'),
                    'mesh',
                    'end_cap_top_new.obj'
                ])},
                {'bottom_endcap_mesh_file': PathJoinSubstitution([
                    FindPackageShare('tensegrity_perception'),
                    'mesh',
                    'end_cap_bottom_new.obj'
                ])},
                {'data_cfg_file': PathJoinSubstitution([
                    FindPackageShare('tensegrity_perception'),
                    'configs',
                    'data_cfg.json'
                ])}
            ]
        )
    ])