from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ros2', 'launch', 'exam', 'step0.launch.py'],  
            output='screen',
            name='step0_launch',
            on_exit=[
                ExecuteProcess(
                    cmd=['ros2', 'launch', 'exam', 'step1.launch.py'],
                    output='screen',
                    name='step1_launch',
                )
            ]
        )
    ])


