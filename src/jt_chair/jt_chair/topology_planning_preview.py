import math
from pathlib import Path

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path as PathMessage
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def graph_markers(graph):
    markers = MarkerArray()

    def add_line(namespace, coordinates, color):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = namespace
        marker.id = len(markers.markers)
        marker.type = Marker.LINE_STRIP
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.035
        marker.color = color
        marker.points = [Point(x=float(x), y=float(y), z=0.04) for x, y, *_ in coordinates]
        markers.markers.append(marker)

    for region in graph['regions']:
        polygon = region['polygon']
        add_line('regions', polygon + polygon[:1], ColorRGBA(r=0.15, g=0.55, b=0.9, a=1.0))
    nodes = {node['id']: (node['x'], node['y']) for node in graph['nodes']}
    for edge in graph['edges']:
        path = edge.get('path', [nodes[edge['from']], nodes[edge['to']]])
        add_line('topological edges', path, ColorRGBA(r=0.85, g=0.45, b=0.05, a=1.0))
    return markers


class TopologyPlanningPreview(Node):
    def __init__(self):
        super().__init__('topology_planning_preview')
        graph_path = Path(self.declare_parameter('graph_file', '').value)
        graph = yaml.safe_load(graph_path.read_text(encoding='utf-8'))
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.graph_publisher = self.create_publisher(MarkerArray, 'topology_preview/graph', qos)
        self.path_publisher = self.create_publisher(PathMessage, 'topology_preview/path', qos)
        self.start_publisher = self.create_publisher(PoseStamped, 'topology_preview/start', qos)
        self.goal_publisher = self.create_publisher(PoseStamped, 'topology_preview/goal', qos)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.set_start, 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.plan_to_goal, 10)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.start = None
        self.request_number = 0
        self.graph_publisher.publish(graph_markers(graph))
        self.get_logger().info('使用 RViz 的 2D Pose Estimate 设置起点，2D Goal Pose 设置终点。')

    def clear_path(self):
        self.path_publisher.publish(PathMessage(header=Header(frame_id='map')))

    def set_start(self, message):
        if message.header.frame_id != 'map':
            self.get_logger().warn('请将 RViz Fixed Frame 设置为 map。')
            return
        self.start = PoseStamped(header=message.header, pose=message.pose.pose)
        self.request_number += 1
        self.clear_path()
        self.start_publisher.publish(self.start)
        self.get_logger().info('起点已设置。使用 2D Goal Pose 拖出终点和朝向。')

    def plan_to_goal(self, goal):
        if goal.header.frame_id != 'map':
            self.get_logger().warn('请将 RViz Fixed Frame 设置为 map。')
            return
        if self.start is None:
            self.get_logger().warn('请先用 2D Pose Estimate 设置起点。')
            return
        if not self.planner.server_is_ready():
            self.get_logger().warn('等待 Planner Server 激活后，再设置一次终点。')
            return
        self.request_number += 1
        request_number = self.request_number
        self.clear_path()
        self.goal_publisher.publish(goal)
        request = ComputePathToPose.Goal(start=self.start, goal=goal, planner_id='GridBased', use_start=True)
        self.planner.send_goal_async(request).add_done_callback(
            lambda future: self.on_goal_response(future, request_number))

    def on_goal_response(self, future, request_number):
        goal_handle = future.result()
        if not goal_handle.accepted:
            if request_number == self.request_number:
                self.get_logger().warn('规划请求被拒绝。请检查 Planner Server 是否处于 active 状态。')
            return
        goal_handle.get_result_async().add_done_callback(
            lambda result: self.show_result(result, request_number))

    def show_result(self, future, request_number):
        if request_number != self.request_number:
            return
        response = future.result()
        poses = response.result.path.poses
        if response.status != GoalStatus.STATUS_SUCCEEDED or not poses:
            self.get_logger().warn('规划未返回路径。请查看 Planner Server 的日志。')
            return
        self.path_publisher.publish(response.result.path)
        length = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                                b.pose.position.y - a.pose.position.y)
                     for a, b in zip(poses, poses[1:]))
        self.get_logger().info(f'规划成功。路径长 {length:.2f} m，共 {len(poses)} 个位姿。')


def main():
    rclpy.init()
    node = TopologyPlanningPreview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
