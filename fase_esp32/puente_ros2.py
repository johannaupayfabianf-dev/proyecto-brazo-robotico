import roslibpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

rclpy.init()
node = rclpy.create_node('puente_node')
pub = node.create_publisher(JointState, '/joint_states', 10)

client = roslibpy.Ros(host='keg-stench-culprit.ngrok-free.dev', port=443, is_secure=True)
client.run(timeout=10)

def callback(msg):
    js = JointState()
    js.header.stamp = node.get_clock().now().to_msg()
    js.name = msg['name']
    js.position = [float(p) for p in msg['position']]
    js.velocity = [0.0] * len(msg['name'])
    js.effort = [0.0] * len(msg['name'])
    pub.publish(js)
    print(f"Publicado: {[round(p,3) for p in js.position]}")

listener = roslibpy.Topic(client, '/joint_states', 'sensor_msgs/JointState')
listener.subscribe(callback)

print('✅ Republicando /joint_states en ROS2...')
rclpy.spin(node)
