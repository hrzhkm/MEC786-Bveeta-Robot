#!/usr/bin/env python3
import asyncio
import os
import json
import websockets
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# --- ROS 2 Node ---
class RobotController(Node):
    def __init__(self):
        super().__init__('mcp_robot_controller')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info("ROS 2 /cmd_vel Publisher sedia.")

    def move_robot(self, direction, speed=0.2, duration=1.0):
        twist = Twist()
        direction = direction.lower()

        if direction == 'forward':
            twist.linear.x = float(speed)
        elif direction == 'backward':
            twist.linear.x = -float(speed)
        elif direction == 'left':
            twist.angular.z = 0.5
        elif direction == 'right':
            twist.angular.z = -0.5
        elif direction == 'stop':
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.get_logger().info(f"Arahan Diterima: {direction.upper()} (Speed: {speed})")
        self.publisher_.publish(twist)

        # Hentikan robot automatik selepas tamat 'duration'
        if direction != 'stop' and duration > 0:
            asyncio.get_event_loop().call_later(duration, self.stop_robot)

    def stop_robot(self):
        self.publisher_.publish(Twist())
        self.get_logger().info("Robot berhenti.")

# --- MCP Client Protocol Handler ---
# Token lives in .env (gitignored): run `source .env` first
MCP_URL = "wss://api.xiaozhi.me/mcp/?token=" + os.environ["XIAOZHI_MCP_TOKEN"]

async def connect_to_xiaozhi_mcp(ros_node):
    while True:
        try:
            print(f"Menghubungkan ke Xiaozhi MCP Endpoint...")
            async with websockets.connect(MCP_URL) as ws:
                print("✅ Berjaya bersambung ke Xiaozhi MCP!")
                
                # 1. Hantar senarai Tool yang disokong oleh Raspberry Pi ke Xiaozhi
                init_tools_payload = {
                    "jsonrpc": "2.0",
                    "method": "tools/list",
                    "result": {
                        "tools": [
                            {
                                "name": "control_robot_motion",
                                "description": "Mengawal pergerakan fizikal Bveeta Mini robot (maju, undur, belok, stop).",
                                "inputSchema": {
                                    "type": "object",
                                    "properties": {
                                        "direction": {
                                            "type": "string",
                                            "enum": ["forward", "backward", "left", "right", "stop"],
                                            "description": "Arah pergerakan."
                                        },
                                        "speed": {
                                            "type": "number",
                                            "default": 0.2,
                                            "description": "Kelajuan dalam m/s."
                                        },
                                        "duration": {
                                            "type": "number",
                                            "default": 1.0,
                                            "description": "Masa bergerak dalam saat."
                                        }
                                    },
                                    "required": ["direction"]
                                }
                            }
                        ]
                    }
                }
                
                # Terima & Kendalikan Mesej dari Xiaozhi Cloud
                async for message in ws:
                    data = json.loads(message)
                    
                    # Apabila Xiaozhi memanggil fungsi 'control_robot_motion'
                    if data.get("method") == "tools/call":
                        params = data.get("params", {})
                        tool_name = params.get("name")
                        args = params.get("arguments", {})

                        if tool_name == "control_robot_motion":
                            direction = args.get("direction", "stop")
                            speed = args.get("speed", 0.2)
                            duration = args.get("duration", 1.0)
                            
                            # Jalankan pergerakan ROS 2
                            ros_node.move_robot(direction, speed, duration)

                            # Hantar maklum balas kejayaan ke Xiaozhi Cloud
                            response = {
                                "jsonrpc": "2.0",
                                "id": data.get("id"),
                                "result": {
                                    "content": [{"type": "text", "text": f"Robot berjaya bergerak ke {direction}."}]
                                }
                            }
                            await ws.send(json.dumps(response))

        except Exception as e:
            print(f"⚠️ Sambungan terputus ({e}). Mencuba semula dalam 5 saat...")
            await asyncio.sleep(5)

async def main():
    rclpy.init()
    ros_node = RobotController()

    # Jalankan ROS 2 spin dan WebSocket asyncio loop serentak
    loop = asyncio.get_event_loop()
    mcp_task = loop.create_task(connect_to_xiaozhi_mcp(ros_node))
    
    try:
        while rclpy.ok():
            rclpy.spin_once(ros_node, timeout_sec=0.1)
            await asyncio.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    asyncio.run(main())