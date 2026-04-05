import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
import random

class ObstacleMover(Node):
    def __init__(self):
        super().__init__('obstacle_mover')
        
        # Internal state storage
        # { name: {'x': float, 'y': float, 'vx': float} }
        self.obstacles = {}
        self.dt = 0.2
        
        # Service Client
        self.client = self.create_client(SetModelState, '/gazebo/set_model_state')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service /gazebo/set_model_state not available, waiting...')

        # Subscription
        self.subscription = self.create_subscription(
            String,
            '/obstacle_name',
            self.obstacle_callback,
            10)

        # Update Timer (5Hz)
        self.timer = self.create_timer(self.dt, self.update_and_publish)
        
        self.get_logger().info('Obstacle Mover Node Started')

    def obstacle_callback(self, msg):
        try:
            # Parse CSV format "name,y_position"
            data = msg.data.split(',')
            if len(data) != 2:
                raise ValueError("Message must be in format 'name,y'")
            
            name = str(data[0].strip())
            y_pos = float(data[1].strip())

            if name not in self.obstacles:
                self.obstacles[name] = {
                    'x': float(random.uniform(-3.0, 3.0)),
                    'y': y_pos,
                    'vx': float(random.uniform(-0.5, 0.5))
                }
                self.get_logger().info(f"Added new obstacle: {name} at y={y_pos}")
            else:
                # Update lane if name already exists
                self.obstacles[name]['y'] = y_pos

        except (ValueError, IndexError) as e:
            self.get_logger().error(f"Failed to parse message '{msg.data}': {e}")

    def update_and_publish(self):
        for name, state in self.obstacles.items():
            # Update position
            state['x'] += state['vx'] * self.dt

            # Boundary logic (Bounce)
            if state['x'] > 4.0:
                state['x'] = 4.0
                state['vx'] *= -1.0
            elif state['x'] < -4.0:
                state['x'] = -4.0
                state['vx'] *= -1.0

            # Prepare Gazebo Request
            request = SetModelState.Request()
            model_state = ModelState()
            model_state.model_name = name
            
            # Position
            model_state.pose.position.x = float(state['x'])
            model_state.pose.position.y = float(state['y'])
            model_state.pose.position.z = 0.25
            
            # Orientation (Identity Quaternion)
            model_state.pose.orientation.x = 0.0
            model_state.pose.orientation.y = 0.0
            model_state.pose.orientation.z = 0.0
            model_state.pose.orientation.w = 1.0
            
            model_state.reference_frame = "world"
            request.model_state = model_state

            # Asynchronous Call
            future = self.client.call_async(request)
            future.add_done_callback(lambda fut, n=name: self.handle_service_response(fut, n))

    def handle_service_response(self, future, name):
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn(f"Gazebo failed to update {name}: {response.status_message}")
        except Exception as e:
            self.get_logger().error(f"Service call failed for {name}: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()