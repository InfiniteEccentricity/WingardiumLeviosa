import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import random


class ObstacleSpawner(Node):
    def __init__(self):
        super().__init__('obstacle_spawner')

        # ── Spawn service ──────────────────────────────────────────────
        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.pub       = self.create_publisher(String, '/obstacle_name', 10)

        while not self.spawn_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /spawn_entity...')

        # ── Obstacle registry ──────────────────────────────────────────
        # { name: { 'y': float, 'vel': float, 'publisher': Publisher } }
        self.obstacles     = {}
        self.active_levels = {}
        self.LEVELS        = [3, 1.5, 0, -1.5, -3]
        self.count         = 0

        # ── Boundaries ────────────────────────────────────────────────
        self.MIN_X = -4.0
        self.MAX_X =  4.0

        # ── Subscribe to model states for position feedback ────────────
        self.create_subscription(
            ModelStates,
            '/model_states',
            self._model_states_cb,
            10
        )

        # ── Timers ────────────────────────────────────────────────────
        self.create_timer(4.0, self.spawn_obstacle)     # spawn every 4 s

    # ------------------------------------------------------------------
    # SDF – box with planar_move plugin, one cmd_vel topic per obstacle
    # ------------------------------------------------------------------
    def _make_sdf(self, name: str) -> str:
        return f"""<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'>
    <static>false</static>
    <kinematic>true</kinematic>

    <link name='link'>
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

    # ------------------------------------------------------------------
    # Spawn timer callback
    # ------------------------------------------------------------------
    def spawn_obstacle(self):
        free_levels = [l for l in self.LEVELS if l not in self.active_levels.values()]
        if not free_levels:
            self.get_logger().info('All lanes occupied – skipping spawn.')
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

            # Random speed and direction
            vel = random.uniform(0.15, 0.45)
            if random.random() < 0.5:
                vel = -vel

            # Create a dedicated cmd_vel publisher for this obstacle
            pub = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)

            self.obstacles[name] = {
                'y':         y,     # fixed lane — never changes
                'vel':       vel,
                'publisher': pub,
            }

            # Send initial velocity immediately
            self._publish_vel(name)

            self.get_logger().info(
                f'Spawned {name}  y={y:.2f}  vel={vel:+.3f} m/s')

            msg = String()
            msg.data = f'{name},{y}'
            self.pub.publish(msg)

        except Exception as exc:
            self.get_logger().error(f'Spawn failed for {name}: {exc}')
            self.active_levels.pop(name, None)

    # ------------------------------------------------------------------
    # Model states callback — bounce logic lives here
    # ------------------------------------------------------------------
    def _model_states_cb(self, msg: ModelStates):
        for i, model_name in enumerate(msg.name):
            if model_name not in self.obstacles:
                continue

            obs = self.obstacles[model_name]
            x   = msg.pose[i].position.x

            # Reverse direction at boundaries and republish
            if x >= self.MAX_X and obs['vel'] > 0:
                obs['vel'] = -obs['vel']
                self._publish_vel(model_name)
            elif x <= self.MIN_X and obs['vel'] < 0:
                obs['vel'] = -obs['vel']
                self._publish_vel(model_name)

    # ------------------------------------------------------------------
    # Publish Twist to an obstacle's cmd_vel topic
    # ------------------------------------------------------------------
    def _publish_vel(self, name: str):
        obs = self.obstacles[name]
        msg = Twist()
        msg.linear.x = obs['vel']   # X-axis motion only
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        obs['publisher'].publish(msg)


# ----------------------------------------------------------------------
def main():
    rclpy.init()
    node = ObstacleSpawner()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()