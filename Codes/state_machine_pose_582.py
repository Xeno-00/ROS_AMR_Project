from threading import Thread
import rclpy
import sys
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2, GripperInterface
import subprocess
import time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header
from builtin_interfaces.msg import Duration

##############################
# Tiago Parameters

JOINT_ARM_NAMES = [
    "torso_lift_joint",
    "arm_1_joint",
    "arm_2_joint",
    "arm_3_joint",
    "arm_4_joint",
    "arm_5_joint",
    "arm_6_joint",
    "arm_7_joint",
    "arm_tool_joint",
]
# Nome del giunto della testa di Tiago
HEAD_JOINT_NAMES = [
    "head_1_joint",  # Yaw (rotazione laterale)
    "head_2_joint",  # Pitch (movimento su e giù)
]
LOWER_HEAD_POSITION = [0.0, -0.35]  # Esempio: nessuna rotazione laterale, abbassamento verso il basso

JOINT_GRIPPER_NAMES = [
    "gripper_left_finger_joint",
    "gripper_right_finger_joint",
]

OPEN_GRIPPER_JOINT_POSITIONS = [0.04, 0.04]
CLOSED_GRIPPER_JOINT_POSITIONS = [0.035, 0.035]

##############################

class StateMachineNode(Node):

    def __init__(self):
        super().__init__('state_machine_node')

        self.state = 0  # Initial state

        self.robot_base_frame = "base_link"

        # Create callback group that allows execution of callbacks in parallel without restrictions
        callback_group_arm = ReentrantCallbackGroup()
        callback_group_gripper = ReentrantCallbackGroup()

        # arm
        self.arm = MoveIt2(
            node=self,
            joint_names=JOINT_ARM_NAMES,
            base_link_name=self.robot_base_frame,
            end_effector_name="gripper_grasping_frame",
            group_name="arm_torso",
            callback_group=callback_group_arm,
        )
        self.arm.planner_id = "RRTConnectkConfigDefault"

        # gripper
        self.gripper = GripperInterface(
            node=self,
            gripper_joint_names=JOINT_GRIPPER_NAMES,
            open_gripper_joint_positions=OPEN_GRIPPER_JOINT_POSITIONS,
            closed_gripper_joint_positions=CLOSED_GRIPPER_JOINT_POSITIONS,
            gripper_group_name="gripper",
            callback_group=callback_group_gripper,
            gripper_command_action_name="gripper_controller/joint_trajectory",
        )

        self.up_pose = {
            "position": [0.3, -0.4, 0.75],  # Move up after grasping
            "orientation": [0.731, -0.001, -0.682, 0.026]
        }

        # Poses target
        self.pose_pose = {
            "position": [0.3, -0.4, 0.6],  # Posizione del target
            "orientation": [0.731, -0.001, -0.682, 0.026] } # Orientamento del target

        # Spin the node in background thread(s) and wait a bit for initialization
        executor = rclpy.executors.MultiThreadedExecutor(4)
        executor.add_node(self)
        executor_thread = Thread(target=executor.spin, daemon=True, args=())
        executor_thread.start()

        # Sleep a while in order to get the first joint state
        self.create_rate(10.0).sleep()

    def move_gripper(self, pos):
        self.gripper.move_to_position(pos)
        print("waiting... :(")
        self.gripper.wait_until_executed()

    def move_to_pose(self, pos, quat):
        self.arm.move_to_pose(position=pos, quat_xyzw=quat)
        self.arm.wait_until_executed()

    def move_to_posepose(self):
        self.get_logger().info("Moving to pose position")
        self.move_to_approach_process = subprocess.Popen([
            "ros2", "run", "exam", "move_arm_pose"
        ])

    def run_state_machine(self):
        while rclpy.ok():
            if self.state == 0:
                self.get_logger().info("State 0: move to pose position")
                if not hasattr(self, 'move_to_approach_process'):
                    self.move_to_posepose()
                if self.move_to_approach_process.poll() is not None:
                    self.get_logger().info("Pose trajectory valid")
                    self.state = 1

            # open gripper
            elif self.state == 1:
                self.get_logger().info("State 1: open gripper")
                self.move_gripper(0.04)
                time.sleep(2)
                self.state = 2

            # detach
            elif self.state == 2:
                self.get_logger().info("State 2: detach")
                time.sleep(5)
                command = [
                    "ros2", "service", "call",
                    "/DETACHLINK",
                    "linkattacher_msgs/srv/DetachLink",
                    "{model1_name: 'tiago', link1_name: 'gripper_left_finger_link', model2_name: 'aruco_cube_exam_id582', link2_name: 'link'}"
                ]
                subprocess.run(command, check=True)
                time.sleep(2)
                self.state = 3

            # move to up position
            elif self.state == 3:
                self.get_logger().info("State 3: Moving up")
                self.move_to_pose(self.up_pose["position"], self.up_pose["orientation"])
                time.sleep(5)
                self.state = 4

            # move to safe position
            elif self.state == 4:
                self.get_logger().info("State 4: Moving to safe pose")
                if not hasattr(self, 'safe_arm_process'):
                    self.safe_arm_process = subprocess.Popen([
                        "ros2", "run", "exam", "safe_arm",
                    ])
                if self.safe_arm_process.poll() is not None:
                    self.get_logger().info("Safe pose reached")
                    self.state = 5

            elif self.state == 5:
                self.get_logger().info("State 5: Task completed")
                self.destroy_node()
                rclpy.shutdown()
                sys.exit(0)
                break


def main(args=None):
    rclpy.init(args=args)

    tiago_move_node = StateMachineNode()

    # Begin state machine
    tiago_move_node.run_state_machine()

    rclpy.spin(tiago_move_node)
    tiago_move_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
