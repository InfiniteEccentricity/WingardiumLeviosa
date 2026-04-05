import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from std_msgs.msg import String
import random

class ObstacleSpawner(Node):

    def __init__(self):
        super().__init__('obstacle_spawner')

        self.cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.pub = self.create_publisher(String, '/obstacle_name', 10)

        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /spawn_entity...')

        self.timer = self.create_timer(4.0, self.spawn_obstacle)

        self.count = 0
        self.active_levels = {}

        self.LEVELS = [3, 1.5, 0, -1.5, -3]

    def spawn_obstacle(self):

        free_levels = [l for l in self.LEVELS if l not in self.active_levels.values()]

        if not free_levels:
            return

        y = random.choice(free_levels)
        x = random.uniform(-3, 3)

        name = f'obstacle_{self.count}'
        self.count += 1

        self.active_levels[name] = y

        req = SpawnEntity.Request()
        req.name = name

        # req.xml = f"""<?xml version='1.0'?>
        # <sdf version='1.6'>
        # <model name='{name}'>
        #     <static>false</static>
        #     <kinematic>true</kinematic>
        #     <link name='link'>
        #     <collision name='collision'>
        #         <geometry>
        #         <box><size>0.5 0.5 0.5</size></box>
        #         </geometry>
        #     </collision>
        #     <visual name='visual'>
        #         <geometry>
        #         <box><size>0.5 0.5 0.5</size></box>
        #         </geometry>
        #         <material>
        #         <ambient>0 1 0 1</ambient>
        #         </material>
        #     </visual>
        #     <inertial>
        #         <mass>1.0</mass>
        #         <inertia>
        #             <ixx>0.1</ixx>
        #             <iyy>0.1</iyy>
        #             <izz>0.1</izz>
        #         </inertia>
        #     </inertial>
        #     </link>
        # </model>
        # </sdf>
        # """
        req.xml = f"""<?xml version='1.0'?>
            <sdf version='1.6'>
            <actor name='{name}'>
                <pose>{x} {y} 0.25 0 0 0</pose>

                <skin>
                <filename>walk.dae</filename>
                </skin>
                <animation name='move'>
                <filename>walk.dae</filename>
                <interpolate_x>true</interpolate_x>
                </animation>

                <script>
                <loop>true</loop>
                <auto_start>true</auto_start>
                <trajectory id='0' type='move'>
                    <waypoint><time>0</time>      <pose>-{half} {y} 0.25 0 0 0</pose></waypoint>
                    <waypoint><time>{t_one}</time> <pose> {half} {y} 0.25 0 0 0</pose></waypoint>
                    <waypoint><time>{t_two}</time> <pose>-{half} {y} 0.25 0 0 0</pose></waypoint>
                </trajectory>
                </script>

                <link name='link'>
                <visual name='visual'>
                    <geometry><box><size>0.5 0.5 0.5</size></box></geometry>
                    <material><ambient>0 1 0 1</ambient></material>
                </visual>
                <collision name='collision'>
                    <geometry><box><size>0.5 0.5 0.5</size></box></geometry>
                </collision>
                </link>

            </actor>
            </sdf>"""

        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y-0.5)
        req.initial_pose.position.z = 0.25

        future = self.cli.call_async(req)
        future.add_done_callback(lambda f: self.after_spawn(f, name))

    def after_spawn(self, future, name):
        try:
            future.result()

            y = self.active_levels.get(name, None)

            if y is None:
                self.get_logger().error(f"No level found for {name}")
                return

            self.get_logger().info(f"Spawned {name} at {y-0.5}")

            msg = String()
            msg.data = f"{name},{float(y-0.5)}"

            self.get_logger().info(f"Publishing: {msg.data}") 
            self.pub.publish(msg)

        except Exception as e:
            self.get_logger().error(f"Spawn failed for {name}: {e}")


def main():
    rclpy.init()
    node = ObstacleSpawner()
    rclpy.spin(node)
    rclpy.shutdown()