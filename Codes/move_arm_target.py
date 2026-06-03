from threading import Thread
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from pymoveit2 import MoveIt2
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import tf2_ros
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
import time
 


class TiagoArucoGrasp(Node):

    def __init__(self):
        super().__init__('tiago_aruco_grasp_target')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # self.timer_target = self.create_timer(0.1, self.timer_target)

        self.robot_base_frame = "base_link"
        self.target_frame = "aruco_marker_frame_target"

        # Create callback group that allows execution of callbacks in parallel without restrictions
        callback_group = ReentrantCallbackGroup()

        JOINT_NAMES = [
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

        # Create MoveIt 2 interface
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=self.robot_base_frame,
            end_effector_name="gripper_grasping_frame",
            group_name="arm_torso",
            callback_group=callback_group,
        )
        self.moveit2.planner_id = "PRMkConfigDefault"

        # Spin the node in background thread(s) and wait a bit for initialization
        executor = rclpy.executors.MultiThreadedExecutor(2)
        executor.add_node(self)
        executor_thread = Thread(target=executor.spin, daemon=True, args=())
        executor_thread.start()
        self.create_rate(10).sleep()

        self.move_to_pose()

    def move_to_pose(self):
    
        t_target = None
        self.get_logger().info("Attendo che il servizio di MoveIt2 sia disponibile...")
        time.sleep(5)  # Attendi 1 secondo
        for _ in range(50):  # Ritenta fino a 5 volte
            try:
                t_target = self.tf_buffer.lookup_transform(
                    self.robot_base_frame,
                    self.target_frame,
                    rclpy.time.Time(),
                    timeout=rclpy.time.Duration(seconds=2)
                )
                break
            except tf2_ros.LookupException:
                self.get_logger().warning("Frame non trovato, riprovo...")
                self.create_rate(1.0).sleep()  # Attendi 1 secondo

        if t_target is None:
            self.get_logger().error("Impossibile trovare la trasformazione")
            return

        pos = [t_target.transform.translation.x, t_target.transform.translation.y, t_target.transform.translation.z]
        quat = [t_target.transform.rotation.x,
                t_target.transform.rotation.y,
                t_target.transform.rotation.z,
                t_target.transform.rotation.w]

        self.moveit2.move_to_pose(position=pos, quat_xyzw=quat)
        self.moveit2.wait_until_executed()
        self.destroy_node()  # Chiudi il nodo una volta completato il movimento
        rclpy.shutdown()     # Chiudi il contesto ROS2


def main(args=None):
    rclpy.init(args=args)

    tiago_move_node = TiagoArucoGrasp()

    rclpy.spin(tiago_move_node)
    tiago_move_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
