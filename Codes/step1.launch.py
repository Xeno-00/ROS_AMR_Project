from launch import LaunchDescription
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Step 1: Launch safe_arm
        ExecuteProcess(
            cmd=['ros2', 'run', 'exam', 'safe_arm'],
            output='screen',
            name='safe_arm',
            on_exit=[
                # Step 2: Launch my_autonomous_localization after Step 1 finishes
                ExecuteProcess(
                    cmd=['ros2', 'run', 'exam', 'my_autonomous_localization'],
                    output='screen',
                    name='my_autonomous_localization',
                    on_exit=[
                        # Step 3: Launch goto_pickplace after Step 2 finishes
                        ExecuteProcess(
                            cmd=['ros2', 'run', 'exam', 'goto_pickplace'],
                            output='screen',
                            name='goto_pickplace',
                            on_exit=[
                                # Step 4: Launch state_machine after Step 3 finishes
                                ExecuteProcess(
                                    cmd=['ros2', 'run', 'exam', 'state_machine_582'],
                                    output='screen',
                                    name='state_machine',
                                    on_exit=[
                                        # Step 5: Launch goto_poseplace after Step 4 finishes
                                        ExecuteProcess(
                                            cmd=['ros2', 'run', 'exam', 'goto_poseplace'],
                                            output='screen',
                                            name='goto_poseplace',
                                            on_exit=[
                                                # Step 6: Launch state_machine_pose after Step 5 finishes
                                                ExecuteProcess(
                                                    cmd=['ros2', 'run', 'exam', 'state_machine_pose_582'],
                                                    output='screen',
                                                    name='state_machine_pose',
                                                    on_exit=[
                                                        # Step 7: Launch goto_initial_position at the end
                                                        ExecuteProcess(
                                                            cmd=['ros2', 'run', 'exam', 'goto_initial_position'],
                                                            output='screen',
                                                            name='goto_initial_position',
                                                        )
                                                    ],
                                                )
                                            ],
                                        )
                                    ],
                                )
                            ],
                        )
                    ],
                )
            ],
        ),
    ])

