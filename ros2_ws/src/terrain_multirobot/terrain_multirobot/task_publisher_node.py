"""Publishes the task list once (latched) from a YAML file so scenarios are repeatable.

tasks.yaml: {tasks: [{x: 1.0, y: -2.0, value: 100.0, discount: 0.98}, ...]}
"""
import json

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from terrain_multirobot_msgs.msg import TaskDone, TaskList, TaskPoint


def load_tasks(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    return [(float(t['x']), float(t['y']), float(t.get('value', 100.0)), float(t.get('discount', 0.98)))
            for t in data['tasks']]


def task_viz(items):
    """A disc and a label per task: orange open, green done."""
    out = MarkerArray()
    for t in items:
        for ns, kind in (('disc', Marker.CYLINDER), ('label', Marker.TEXT_VIEW_FACING)):
            m = Marker(ns=ns, id=t['id'], type=kind)
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y = t['x'], t['y']
            m.pose.orientation.w = 1.0
            m.color.a = 1.0
            if ns == 'disc':
                m.scale.x = m.scale.y = 0.9
                m.scale.z = 0.02
                m.color.r, m.color.g = (0.1, 0.8) if t['done'] else (1.0, 0.55)
            else:
                m.pose.position.y -= 0.7
                m.pose.position.z = 0.1
                m.scale.z = 0.5
                m.color.r = m.color.g = m.color.b = 1.0
                m.text = f"T{t['id']} R{t['robot']}" if t['done'] else f"T{t['id']}"
            out.markers.append(m)
    return out


class TaskPublisher(Node):
    def __init__(self):
        super().__init__('task_publisher')
        self.declare_parameter('tasks_file', '')
        tasks = load_tasks(self.get_parameter('tasks_file').value)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = self.create_publisher(TaskList, '/cbba/tasks', qos)
        msg = TaskList()
        for i, (x, y, value, discount) in enumerate(tasks):
            msg.tasks.append(TaskPoint(id=i, x=x, y=y, value=value, discount=discount))
        pub.publish(msg)
        self.get_logger().info(f'published {len(tasks)} tasks')

        # Display feed for Unity's TaskMarkerDisplay: positions plus who finished what, once per second.
        self.tasks = tasks
        self.done = {}
        self.create_subscription(TaskDone, '/cbba/done', self.on_done, 20)
        self.marker_pub = self.create_publisher(String, '/cbba/task_markers', 5)
        self.viz_pub = self.create_publisher(MarkerArray, '/cbba/task_viz', 5)   # same, for RViz
        self.create_timer(1.0, self.publish_markers)

    def on_done(self, msg):
        self.done[msg.task_id] = msg.robot_id

    def publish_markers(self):
        items = [{'id': i, 'x': x, 'y': y, 'done': i in self.done, 'robot': self.done.get(i, -1)}
                 for i, (x, y, _, _) in enumerate(self.tasks)]
        self.marker_pub.publish(String(data=json.dumps({'tasks': items})))
        self.viz_pub.publish(task_viz(items))


def main(args=None):
    rclpy.init(args=args)
    node = TaskPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
