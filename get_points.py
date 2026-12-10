#!/usr/bin/env python3
import argparse
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
import yaml


REGION_CLOSE_DISTANCE = 0.12


def region_at(regions, point):
    for region in regions:
        inside = False
        polygon = region['polygon']
        for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
            if (y0 > point.y) != (y1 > point.y):
                if point.x < (x1 - x0) * (point.y - y0) / (y1 - y0) + x0:
                    inside = not inside
        if inside:
            return region['id']
    raise ValueError(f'端点 [{point.x}, {point.y}] 不在已标定区域内。')


def load_graph(graph_path):
    graph = yaml.safe_load(graph_path.read_text(encoding='utf-8'))
    if not isinstance(graph, dict) or not isinstance(graph.get('regions'), list):
        raise ValueError('图文件需要包含 regions 列表。')
    return graph


def write_graph(graph_path, graph):
    with NamedTemporaryFile(
        mode='w', encoding='utf-8', dir=graph_path.parent, delete=False
    ) as temporary:
        temporary_path = Path(temporary.name)
        try:
            yaml.safe_dump(graph, temporary, sort_keys=False, allow_unicode=True)
            temporary.close()
            temporary_path.replace(graph_path)
        finally:
            temporary_path.unlink(missing_ok=True)


def save_region(graph_path, region_id, vertices):
    try:
        graph = load_graph(graph_path)
    except FileNotFoundError:
        graph = {'regions': [], 'nodes': [], 'edges': []}
    if any(region['id'] == region_id for region in graph['regions']):
        raise ValueError(f'区域 {region_id} 已存在，请使用不同的区域名称。')
    area_twice = sum(
        x0 * y1 - x1 * y0
        for (x0, y0), (x1, y1) in zip(vertices, vertices[1:] + vertices[:1])
    )
    if abs(area_twice) < 1e-6:
        raise ValueError('区域面积为零，请沿边界重新点选顶点。')
    graph['regions'].append({'id': region_id, 'polygon': vertices})
    write_graph(graph_path, graph)


def save_segment(graph_path, start, end, width, bidirectional):
    graph = load_graph(graph_path)
    nodes = graph.setdefault('nodes', [])
    edges = graph.setdefault('edges', [])
    start_region = region_at(graph['regions'], start)
    end_region = region_at(graph['regions'], end)
    node_ids = {node['id'] for node in nodes}
    index = len(edges) + 1
    while f'passage_{index}_a' in node_ids or f'passage_{index}_b' in node_ids:
        index += 1
    start_id = f'passage_{index}_a'
    end_id = f'passage_{index}_b'
    nodes.extend([
        {'id': start_id, 'region': start_region, 'x': start.x, 'y': start.y},
        {'id': end_id, 'region': end_region, 'x': end.x, 'y': end.y},
    ])
    edge = {'from': start_id, 'to': end_id, 'width': width, 'risk': 0.0,
            'reverse_required': False}
    edges.append(edge)
    if bidirectional:
        edges.append({**edge, 'from': end_id, 'to': start_id})
    write_graph(graph_path, graph)


class PointPicker(Node):
    def __init__(self, args):
        super().__init__('point_picker')
        self.subscription = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.listener_callback,
            10)
        self.has_point_publisher = None
        self.create_timer(
            2.0, self.check_point_publisher, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.point_count = 1
        self.args = args
        self.pending_point = None
        self.line_points = []
        self.region_vertices = []
        self.region_saved = False
        if args.segments or args.graph:
            qos = QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.marker_publisher = self.create_publisher(
                Marker, '/topology_annotation/segments', qos)
        if args.region:
            self.get_logger().info(
                f'请沿 {args.region} 的边界依次点选顶点。点回黄色起点可闭合并保存。')
        elif args.segments or args.graph:
            self.get_logger().info('请在 map 坐标系下，每两个点标定一条直线。')
        else:
            self.get_logger().info('请在 RViz 中使用 Publish Point 点击地图。')

    def check_point_publisher(self):
        topic = self.subscription.topic_name
        has_publisher = self.count_publishers(topic) > 0
        if has_publisher == self.has_point_publisher:
            return
        self.has_point_publisher = has_publisher
        if has_publisher:
            self.get_logger().info(f'已发现 {topic} 的发布端，可以使用 Publish Point 点选。')
        else:
            domain_id = self.context.get_domain_id()
            localhost_only = os.environ.get('ROS_LOCALHOST_ONLY') or '0'
            self.get_logger().warn(
                f'未发现 {topic} 的发布端。当前 ROS_DOMAIN_ID={domain_id}，'
                f'ROS_LOCALHOST_ONLY={localhost_only}。请确认 RViz 已打开，'
                '并在取点终端使用与 RViz 相同的设置后重启脚本。')

    def listener_callback(self, msg):
        x = round(msg.point.x, 3)
        y = round(msg.point.y, 3)
        if self.args.segments or self.args.graph:
            if msg.header.frame_id != 'map':
                self.get_logger().warn('请将 RViz 的 Fixed Frame 设置为 map。')
                return
            if not (math.isfinite(x) and math.isfinite(y)):
                self.get_logger().warn('请在地图上选择有效坐标。')
                return
            if self.args.region:
                self.record_region_vertex(x, y)
            else:
                self.record_segment_point(Point(x=x, y=y, z=0.02))
            return
        print(f"第 {self.point_count} 个点: [{x}, {y}],", flush=True)
        self.point_count += 1

    def record_region_vertex(self, x, y):
        if self.region_vertices and math.dist((x, y), self.region_vertices[0]) <= REGION_CLOSE_DISTANCE:
            if len(self.region_vertices) < 3:
                self.get_logger().warn('请至少点选三个不同的顶点，再点回黄色起点。')
                return
            try:
                save_region(self.args.graph, self.args.region, self.region_vertices)
            except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
                self.get_logger().error(str(error))
                return
            self.region_saved = True
            self.publish_region_preview()
            print(f'区域 {self.args.region} 已写入 {self.args.graph}', flush=True)
            return

        vertex = [x, y]
        if vertex in self.region_vertices:
            self.get_logger().warn('这个顶点已记录，请选择下一个顶点。')
            return
        self.region_vertices.append(vertex)
        self.publish_region_preview()
        print(f'顶点 {len(self.region_vertices)} [{x}, {y}]', flush=True)

    def publish_region_preview(self):
        points = [Point(x=x, y=y, z=0.02) for x, y in self.region_vertices]
        outline = Marker()
        outline.header.frame_id = 'map'
        outline.ns = f'topology_region/{self.args.region}'
        outline.type = Marker.LINE_STRIP
        outline.pose.orientation.w = 1.0
        outline.scale.x = 0.035
        outline.color = ColorRGBA(r=0.05, g=0.75, b=0.45, a=1.0)
        outline.points = points + points[:1] if self.region_saved else points
        self.marker_publisher.publish(outline)

        vertices = Marker()
        vertices.header = outline.header
        vertices.ns = outline.ns
        vertices.id = 1
        vertices.type = Marker.POINTS
        vertices.pose.orientation.w = 1.0
        vertices.scale.x = vertices.scale.y = 2.0 * REGION_CLOSE_DISTANCE
        vertices.color = outline.color
        vertices.points = points
        vertices.colors = [ColorRGBA(r=1.0, g=0.83, b=0.08, a=1.0)] + [
            outline.color for _ in points[1:]]
        self.marker_publisher.publish(vertices)

    def record_segment_point(self, point):
        if self.args.graph:
            try:
                if self.pending_point is None:
                    region_at(load_graph(self.args.graph)['regions'], point)
                elif point.x != self.pending_point.x or point.y != self.pending_point.y:
                    save_segment(
                        self.args.graph, self.pending_point, point, self.args.width,
                        self.args.bidirectional)
            except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
                self.get_logger().error(str(error))
                return
        if self.pending_point is None:
            self.pending_point = point
            print(f'起点 [{point.x}, {point.y}]', flush=True)
        elif point.x == self.pending_point.x and point.y == self.pending_point.y:
            self.get_logger().warn('请在另一个位置选择终点。')
            return
        else:
            start = self.pending_point
            self.line_points.extend((start, point))
            self.pending_point = None
            print(
                f'线段 {len(self.line_points) // 2}  '
                f'[[{start.x}, {start.y}], [{point.x}, {point.y}]]', flush=True)
            if self.args.graph:
                print(f'已写入 {self.args.graph}', flush=True)

        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'topology_annotation'
        marker.type = Marker.LINE_LIST
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.035
        marker.color.r = 0.1
        marker.color.g = 0.65
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.points = self.line_points
        self.marker_publisher.publish(marker)

        marker.id = 1
        marker.type = Marker.POINTS
        marker.scale.x = marker.scale.y = 0.09
        marker.points = self.line_points + ([self.pending_point] if self.pending_point else [])
        self.marker_publisher.publish(marker)


def main():
    parser = argparse.ArgumentParser(description='在 RViz 中标定区域顶点或拓扑线段。')
    parser.add_argument('--segments', action='store_true', help='每两个点生成一条直线预览')
    parser.add_argument('--graph', type=Path, help='区域和拓扑边保存的 YAML 路径')
    parser.add_argument('--region', help='录制指定名称的区域，首次保存时创建图文件')
    parser.add_argument('--width', type=float, help='本次标定的通道净宽，单位为米')
    parser.add_argument('--bidirectional', action='store_true', help='为线段同时写入两个方向')
    args = parser.parse_args(remove_ros_args()[1:])
    if args.graph:
        args.graph = args.graph.resolve()
    if args.region:
        if not args.graph:
            parser.error('--region 需要 --graph 指定保存区域的 YAML')
        if args.width is not None or args.bidirectional or args.segments:
            parser.error('--region 用于录制区域，请另行启动脚本录制拓扑边')
    elif args.graph:
        if args.width is None or not math.isfinite(args.width) or args.width <= 0:
            parser.error('--graph 需要一个大于零的 --width')
        try:
            graph = load_graph(args.graph)
            if not graph['regions']:
                raise ValueError('图文件还没有区域。')
        except FileNotFoundError:
            parser.error(f'找不到 {args.graph}。请先用 --region 区域名录制区域。')
        except (OSError, ValueError, yaml.YAMLError) as error:
            parser.error(str(error))
    elif args.width is not None or args.bidirectional:
        parser.error('--width 和 --bidirectional 用于 --graph 保存模式')
    rclpy.init()
    node = PointPicker(args)
    try:
        if args.region:
            while rclpy.ok() and not node.region_saved:
                rclpy.spin_once(node)
            if node.region_saved and rclpy.ok():
                node.marker_publisher.wait_for_all_acked(Duration(seconds=0.5))
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
