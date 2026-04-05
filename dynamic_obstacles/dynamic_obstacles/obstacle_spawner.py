import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import random


DT = 0.05   # 20 Hz


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__('obstacle_spawner')

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.pub       = self.create_publisher(String, '/obstacle_name', 10)

        while not self.spawn_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /spawn_entity...')


        self.obstacles     = {}
        self.active_levels = {}
        self.LEVELS        = [3, 1.5, 0, -1.5, -3]
        self.count         = 0

        self.MIN_X = -4.0
        self.MAX_X =  4.0


        self.create_timer(4.0, self.spawn_obstacle)  
        self.create_timer(DT,  self._motion_loop)    


    def _make_sdf(self, name: str) -> str:
        return f"""<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'>
    <static>false</static>
    <kinematic>true</kinematic>
    <link name='link'>
      <gravity>false</gravity>          <!-- no gravity pulling it over -->
      <velocity_decay>
        <angular>1.0</angular>          <!-- kills any angular velocity instantly -->
      </velocity_decay>
      <collision name='collision'>
        <geometry><box><size>0.5 0.5 0.5</size></box></geometry>
      </collision>
      <visual name='visual'>
        <geometry><box><size>0.5 0.5 0.5</size></box></geometry>
        <material><ambient>0 1 0 1</ambient></material>
      </visual>
      <inertial>
        <mass>1.0</mass>
        <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
      </inertial>
    </link>
    <plugin name='planar_move' filename='libgazebo_ros_planar_move.so'>
      <ros>
        <namespace>/{name}</namespace>
        <remapping>cmd_vel:=cmd_vel</remapping>
      </ros>
      <update_rate>20</update_rate>
    </plugin>
  </model>
</sdf>"""


    def spawn_obstacle(self):
        free_levels = [l for l in self.LEVELS if l not in self.active_levels.values()]
        if not free_levels:
            self.get_logger().info('All lanes occupied – skipping.')
            return

        y_lane  = random.choice(free_levels)
        y_spawn = float(y_lane - 0.5)
        x_spawn = random.uniform(self.MIN_X, self.MAX_X)

        name = f'obstacle_{self.count}'
        self.count += 1
        self.active_levels[name] = y_lane

        req = SpawnEntity.Request()
        req.name = name
        req.xml  = self._make_sdf(name)
        req.initial_pose.position.x = x_spawn
        req.initial_pose.position.y = y_spawn
        req.initial_pose.position.z = 0.25

        future = self.spawn_cli.call_async(req)
        future.add_done_callback(
            lambda f: self._after_spawn(f, name, x_spawn, y_spawn))

    def _after_spawn(self, future, name, x, y):
        try:
            future.result()
        except Exception as exc:
            self.get_logger().error(f'Spawn failed for {name}: {exc}')
            self.active_levels.pop(name, None)
            return

        vel = random.uniform(1.0, 2.0)
        if random.random() < 0.5:
            vel = -vel

        pub = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)

        self.obstacles[name] = {
            'x':       x,
            'y':       y,
            'vel':     vel,
            'pub':     pub,
            'active':  False,
        }

        self.get_logger().info(
            f'Spawned {name}  y={y:.2f}  vel={vel:+.3f} m/s')

        def activate():
            if name in self.obstacles:
                self.obstacles[name]['active'] = True
                self.get_logger().info(f'{name} now active')

        self._oneshot(2.0, activate)

        msg = String()
        msg.data = f'{name},{y}'
        self.pub.publish(msg)

    def _motion_loop(self):
        for name, obs in self.obstacles.items():
            if not obs['active']:
                continue

            obs['x'] += obs['vel'] * DT

            if obs['x'] >= self.MAX_X and obs['vel'] > 0:
                obs['vel'] = -obs['vel']
                obs['x']   =  self.MAX_X
            elif obs['x'] <= self.MIN_X and obs['vel'] < 0:
                obs['vel'] = -obs['vel']
                obs['x']   =  self.MIN_X

            twist = Twist()
            twist.linear.x = obs['vel']
            obs['pub'].publish(twist)

    def _oneshot(self, delay: float, callback):
        """Fire callback once after delay seconds, then cancel the timer."""
        handle = [None]

        def _cb():
            callback()
            if handle[0] is not None:
                handle[0].cancel()

        handle[0] = self.create_timer(delay, _cb)


def main():
    rclpy.init()
    node = ObstacleSpawner()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()