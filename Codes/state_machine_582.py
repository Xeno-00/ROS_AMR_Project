from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2, GripperInterface
import time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Header
from builtin_interfaces.msg import Duration
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_ros
import subprocess
import sys

##############################
# Tiago Parameters
JOINT_ARM_NAMES = [
    "torso_lift_joint", "arm_1_joint", "arm_2_joint", "arm_3_joint",
    "arm_4_joint", "arm_5_joint", "arm_6_joint", "arm_7_joint", "arm_tool_joint"
]
HEAD_JOINT_NAMES = ["head_1_joint", "head_2_joint"]
LOWER_HEAD_POSITION = [0.0, -0.35]  # Esempio: nessuna rotazione laterale, abbassamento verso il basso
JOINT_GRIPPER_NAMES = ["gripper_left_finger_joint", "gripper_right_finger_joint"]
OPEN_GRIPPER_JOINT_POSITIONS = [0.04, 0.04]
CLOSED_GRIPPER_JOINT_POSITIONS = [0.035, 0.035]

##############################

class StateMachineNode(Node):

    def __init__(self):
        super().__init__('state_machine_node')
        self.state = 0  # Stato iniziale
        self.robot_base_frame = "base_link"

        # Callback group che consente l'esecuzione in parallelo di callback senza restrizioni
        callback_group_arm = ReentrantCallbackGroup()
        callback_group_gripper = ReentrantCallbackGroup()

        # Inizializzazione braccio
        self.arm = MoveIt2(
            node=self,
            joint_names=JOINT_ARM_NAMES,
            base_link_name=self.robot_base_frame,
            end_effector_name="gripper_grasping_frame",
            group_name="arm_torso",
            callback_group=callback_group_arm,
        )
        self.arm.planner_id = "RRTConnectkConfigDefault"

        # Inizializzazione gripper
        self.gripper = GripperInterface(
            node=self,
            gripper_joint_names=JOINT_GRIPPER_NAMES,
            open_gripper_joint_positions=OPEN_GRIPPER_JOINT_POSITIONS,
            closed_gripper_joint_positions=CLOSED_GRIPPER_JOINT_POSITIONS,
            gripper_group_name="gripper",
            callback_group=callback_group_gripper,
            gripper_command_action_name="gripper_controller/joint_trajectory",
        )

        # Publisher per il comando della testa
        self.head_cmd_pub = self.create_publisher(JointTrajectory, '/head_controller/joint_trajectory', 10)

        # Poses target
        self.target_pose = {
            "position": [0.3, -0.4, 0.6],  # Posizione del target
            "orientation": [0.731, -0.001, -0.682, 0.026]  # Orientamento del target
        }
        self.up_pose = {
            "position": [0.3, -0.4, 0.75],  # Posizione in alto dopo la presa
            "orientation": [0.731, -0.001, -0.682, 0.026]
        }

        # TF2 buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Inizializzazione dei thread e dell'executor
        executor = rclpy.executors.MultiThreadedExecutor(4)
        executor.add_node(self)
        executor_thread = Thread(target=executor.spin, daemon=True, args=())
        executor_thread.start()

        # Sleep a while in order to get the first joint state
        self.create_rate(10.0).sleep()

    def lower_head(self):
        self.get_logger().info("Moving head...")
        jt = JointTrajectory()
        jt.header = Header()
        jt.joint_names = ['head_1_joint', 'head_2_joint']
        jtp = JointTrajectoryPoint()
        jtp.positions = [0.0, -0.95]  # Abbassamento della testa
        jtp.time_from_start = Duration(sec=2)
        jt.points.append(jtp)
        self.head_cmd_pub.publish(jt)
        self.get_logger().info("Head set")

    def move_gripper(self, pos):
        self.gripper.move_to_position(pos)
        self.gripper.wait_until_executed()

    def move_to_pose(self, pos, quat):
        self.arm.move_to_pose(position=pos, quat_xyzw=quat)
        self.arm.wait_until_executed()

    def launch_broadcaster(self):
        self.get_logger().info("Launching broadcaster...")
        while True:
            self.broadcaster_process = subprocess.Popen([
                "ros2", "run", "exam", "aruco_grasp_pose_broadcaster"
            ])
            time.sleep(2)
            if self.broadcaster_process.poll() is None:
                self.get_logger().info("Broadcaster node correctly launched")
                break
            else:
                self.get_logger().warning("Error in launching broadcaster, retrying...")

    def move_to_approach(self):
        self.get_logger().info("Moving to approach frame")
        self._move_to_frame("aruco_marker_frame_approach")

    def move_to_target(self):
        self.get_logger().info("Moving to target frame")
        self._move_to_frame("aruco_marker_frame_target")

    def _move_to_frame(self, target_frame):
        t_target = None
        for _ in range(50):  # Ritenta fino a 50 volte
            try:
                t_target = self.tf_buffer.lookup_transform(
                    self.robot_base_frame,
                    target_frame,
                    rclpy.time.Time(),
                    timeout=rclpy.time.Duration(seconds=2)
                )
                break
            except tf2_ros.LookupException:
                self.get_logger().warning("Frame non trovato, riprovo...")
                time.sleep(1)

        if t_target is None:
            self.get_logger().error("Impossibile trovare la trasformazione")
            return

        pos = [t_target.transform.translation.x, t_target.transform.translation.y, t_target.transform.translation.z]
        quat = [t_target.transform.rotation.x,
                t_target.transform.rotation.y,
                t_target.transform.rotation.z,
                t_target.transform.rotation.w]

        self.arm.move_to_pose(position=pos, quat_xyzw=quat)
        self.arm.wait_until_executed()

    def run_state_machine(self):
        rate = self.create_rate(1)  # 1Hz for state machine
        while rclpy.ok():
            if self.state == 0:
                self.get_logger().info("Launching Aruco node...")
                self.aruco_process = subprocess.Popen([
                    "ros2", "launch", "lab3", "aruco.launch.py",
                    "marker_id:=582", "marker_size:=0.04667"
                ])
                self.get_logger().info("Aruco node launched")
                self.move_gripper(0.04)
                self.lower_head()
                time.sleep(1)
                self.state = 1
            elif self.state == 1:
                self.get_logger().info("Waiting for broadcaster...")
                self.launch_broadcaster()
                time.sleep(5)
                self.state = 2
            elif self.state == 2:
                self.get_logger().info("Starting move_to_approach...")
                self.move_to_approach()
                self.state = 3
            elif self.state == 3:
                self.get_logger().info("Starting move_to_target...")
                self.move_to_target()
                self.state = 4
            elif self.state == 4:
                self.move_gripper(0.035)
                time.sleep(1)
                self.state = 5
            elif self.state == 5:
                command = [
                    "ros2", "service", "call",
                    "/ATTACHLINK",
                    "linkattacher_msgs/srv/AttachLink",
                    "{model1_name: 'tiago', link1_name: 'gripper_left_finger_link', model2_name: 'aruco_cube_exam_id582', link2_name: 'link'}"
                ]
                subprocess.run(command, check=True)
                time.sleep(1)
                self.state = 6
            elif self.state == 6:
                self.move_to_pose(self.up_pose["position"], self.up_pose["orientation"])
                time.sleep(1)
                self.state = 7
            elif self.state == 7:
                self.get_logger().info("State 7: Task completed")
                self.destroy_node()
                rclpy.shutdown()
                sys.exit(0)
                break
            rate.sleep()

def main(args=None):
    rclpy.init(args=args)

    tiago_move_node = StateMachineNode()

    # Inizio del ciclo della macchina a stati in un thread separato
    thread = Thread(target=tiago_move_node.run_state_machine)
    thread.start()

    rclpy.spin(tiago_move_node)
    tiago_move_node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
