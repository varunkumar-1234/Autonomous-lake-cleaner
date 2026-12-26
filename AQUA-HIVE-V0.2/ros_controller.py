"""ROS 2 input/output boundary for the common observation-only policy."""
import argparse
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from basin import BAFFLES
from control import Controller


class ControllerNode(Node):
    def __init__(self, seed, jets, hardware):
        super().__init__("aqua_hive_controller")
        self.controller = Controller(seed,jets,BAFFLES if hardware=="baffles" else ())
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.RELIABLE)
        self.commands = self.create_publisher(String,"/aqua_hive/commands",qos)
        self.create_subscription(String,"/aqua_hive/tick",self.on_tick,qos)

    def on_tick(self, message):
        try:
            packet=json.loads(message.data)
            commands=self.controller.tick(packet)
        except (ValueError,KeyError,TypeError) as error:
            self.get_logger().error(str(error))
            return
        response=String(data=json.dumps({"time_s":packet["time_s"],"commands":commands},allow_nan=False))
        self.commands.publish(response)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed",type=int,default=41001)
    parser.add_argument("--jets-off",dest="jets",action="store_false")
    parser.add_argument("--hardware",choices=("clear","pump","baffles"),default="clear")
    args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args)
    node=ControllerNode(args.seed,args.jets,args.hardware)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
