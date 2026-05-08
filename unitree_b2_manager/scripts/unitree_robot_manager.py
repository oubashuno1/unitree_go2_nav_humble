import subprocess
import json
import os
import yaml
import math
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from rmf_fleet_msgs.msg import FleetState

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

# ------------------------------------------------------------------------------
# Fleet Manager Node
# ------------------------------------------------------------------------------
class UnitreeFleetManager(Node):
    def __init__(self):
        super().__init__('unitree_robot_manager')
        
        # Parameters
        self.declare_parameter('sn', '')
        self.sn = self.get_parameter('sn').value
        self.fleet_name = 'b2_fleet'
        nav_graph_path = ''
        
        # Derive default level_name from nav graph (map_name) if available
        self.default_level_name = 'L1'
        try:
            with open(nav_graph_path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)
                # Common keys: map_name or map
                lvl = data.get('map_name') or data.get('map')
                if isinstance(lvl, str) and lvl.strip():
                    self.default_level_name = lvl.strip()
                    self.get_logger().info(f"Default level_name set to: {self.default_level_name} from nav_graph")
        except Exception as e:
            self.get_logger().warn(f"Failed to read level_name from nav_graph: {e}. Using default {self.default_level_name}")
        
        # Store managed robots: name -> {process, execution, target_pos}
        self.robots = {}
        
        # Subscribe to Fleet States for basic process/task monitoring.
        self.create_subscription(
            FleetState, 
            'fleet_states', 
            self.fleet_state_callback,
            10
        )

        # Command Interface to Add Robots
        self.create_subscription(
            String,
            'add_robot_cmd',
            self.add_robot_callback,
            10
        )
        self.get_logger().info("Listening for new robots on topic: /add_robot_cmd")
        
        # Persistent registry
        self._registry_path = os.path.join(os.path.expanduser("~"), ".rmf", "unitree_b2_manager", "robots.json")
        self._robot_registry = []
        self._load_registry_and_spawn()

        # Publisher for hot-updating level_name via ROS2 topic
        self.level_name_pub = self.create_publisher(String, 'set_level_name', 10)

        # MQTT 客户端 — 接收 Admin 转发的配置
        self.sn = self.get_parameter('sn').value or 'default'
        self.mqtt_client = None
        self.mqtt_connected = False
        self.processed_reqs = set()  # reqId 去重
        self._setup_mqtt()

    def dist(self, p1, p2):
        return math.sqrt((p1[0]-p2[0])**2 + (p1[1]-p2[1])**2)

    def fleet_state_callback(self, msg):
        if msg.name != self.fleet_name:
            return
            
        for robot_state in msg.robots:
            name = robot_state.name
            if name not in self.robots:
                continue

            robot = self.robots[name]
            execution = robot.get('execution')
            idle_mode = getattr(robot_state.mode, 'MODE_IDLE', 0)
            if not execution or robot_state.mode.mode != idle_mode:
                continue

            target_pos = robot.get('target_pos')
            if target_pos:
                pos = [robot_state.location.x, robot_state.location.y, robot_state.location.yaw]
                d = self.dist(pos, target_pos)
                if d >= 0.5:
                    continue
                self.get_logger().info(f"[{name}] Arrived at target (dist={d:.2f})")

            execution()
            robot['execution'] = None
            robot['target_pos'] = None

    def add_robot_callback(self, msg):
        try:
            data = json.loads(msg.data)
            name = data.get('name')
            domain_id = int(data.get('domain_id', 0))
            interface = data.get('interface', 'eth0')
            robot_model = data.get('robot_model', 'b2')
            
            if name:
                self.add_robot(name, domain_id, interface, robot_model)
        except Exception as e:
            self.get_logger().error(f"Failed to parse add_robot_cmd: {e}")

    def add_robot(self, name, domain_id, network_interface='eth0', robot_model='b2'):
        if name in self.robots:
            self.get_logger().warn(f"Robot {name} already exists.")
            return

        self.get_logger().info(f"Adding robot: {name} on Domain {domain_id}, model={robot_model}")

        # 1. Spawn the unitree_b2_manager process
        cmd = [
            'ros2', 'run', 'unitree_b2_manager', 'unitree_b2_manager',
            '--ros-args',
            '-p', f'robot_name:={name}',
            '-p', f'fleet_name:={self.fleet_name}',
            '-p', f'level_name:={self.default_level_name}',
            '-p', f'domain_id:={domain_id}',
            '-p', f'network_interface:={network_interface}',
            '-p', f'robot_model:={robot_model}'
        ]
        
        proc = subprocess.Popen(cmd)
        
        self.robots[name] = {
            'process': proc,
            'execution': None,
            'target_pos': None
        }
        self.get_logger().info(f"Robot {name} added and process started.")
        
        # Persist registry
        if not any(r.get('name') == name for r in self._robot_registry):
            self._robot_registry.append({
                'name': name,
                'domain_id': domain_id,
                'interface': network_interface
            })
            self._save_registry()
    
    def _load_registry_and_spawn(self):
        try:
            os.makedirs(os.path.dirname(self._registry_path), exist_ok=True)
            if os.path.exists(self._registry_path):
                with open(self._registry_path, 'r', encoding='utf-8') as f:
                    self._robot_registry = json.load(f)
                for r in self._robot_registry:
                    name = r.get('name')
                    domain_id = int(r.get('domain_id', 0))
                    interface = r.get('interface', 'eth0')
                    # Spawn existing robots
                    try:
                        self.add_robot(name, domain_id, interface)
                    except Exception as e:
                        self.get_logger().error(f"Failed to restore robot {name}: {e}")
            else:
                self._robot_registry = []
        except Exception as e:
            self.get_logger().error(f"Registry load error: {e}")
            self._robot_registry = []
    
    def _save_registry(self):
        try:
            os.makedirs(os.path.dirname(self._registry_path), exist_ok=True)
            with open(self._registry_path, 'w', encoding='utf-8') as f:
                json.dump(self._robot_registry, f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.get_logger().error(f"Registry save error: {e}")

    def _setup_mqtt(self):
        if mqtt is None:
            self.get_logger().warn("paho-mqtt not installed, skipping MQTT setup")
            return
        try:
            self.mqtt_client = mqtt.Client(client_id=f'fleet_adapter_{self.sn}')
            self.mqtt_client.on_connect = self._on_mqtt_connect
            self.mqtt_client.on_message = self._on_mqtt_message
            self.mqtt_client.connect('localhost', 1883, 60)
            self.mqtt_client.loop_start()
            self.get_logger().info("MQTT client connected to localhost:1883")
        except Exception as e:
            self.get_logger().error(f"MQTT setup failed: {e}")

    def _on_mqtt_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.mqtt_connected = True
            topic = f"local/{self.sn}/config"
            client.subscribe(topic, qos=2)
            self.get_logger().info(f"MQTT connected, subscribed to {topic}")
        else:
            self.get_logger().error(f"MQTT connection failed: rc={rc}")

    def _on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
            req_id = payload.get('reqId', '')
            if req_id in self.processed_reqs:
                self.get_logger().info(f"Duplicate reqId, skipping: {req_id}")
                return
            self.processed_reqs.add(req_id)
            if len(self.processed_reqs) > 500:
                self.processed_reqs.clear()

            self.get_logger().info(f"Received config: reqId={req_id}")
            self._process_config(payload)
        except Exception as e:
            self.get_logger().error(f"MQTT message handling error: {e}")

    def _process_config(self, payload):
        sn = payload.get('sn', self.sn)
        req_id = payload.get('reqId', '')
        robot_name = payload.get('robot_name', '')
        runtime = payload.get('runtime', {})
        startup = payload.get('startup', {})
        apply_policy = payload.get('applyPolicy', {})

        restart_needed = False
        restart_triggered = False
        nav_graph_path = startup.get('nav_graph_path', '')

        if runtime and runtime.get('level_name'):
            level = runtime['level_name']
            self.get_logger().info(f"Hot-updating level_name to: {level}")
            msg = String()
            msg.data = level
            self.level_name_pub.publish(msg)
            self.default_level_name = level

        if startup:
            restart_needed = True
            target_robot_name = robot_name or sn
            if target_robot_name in self.robots:
                old_proc = self.robots[target_robot_name].get('process')
                if old_proc and old_proc.poll() is None:
                    self.get_logger().info(f"Terminating old process for {target_robot_name}")
                    old_proc.terminate()
                    try:
                        old_proc.wait(timeout=5)
                    except Exception:
                        old_proc.kill()

            domain_id = startup.get('robot_domain_id', 0)
            interface = startup.get('network_interface', 'eth0')
            fleet_name = startup.get('fleet_name', self.fleet_name)
            level = runtime.get('level_name', self.default_level_name)

            cmd = [
                'ros2', 'run', 'unitree_b2_manager', 'unitree_b2_manager',
                '--ros-args',
                '-p', f'robot_name:={target_robot_name}',
                '-p', f'fleet_name:={fleet_name}',
                '-p', f'level_name:={level}',
                '-p', f'domain_id:={domain_id}',
                '-p', f'network_interface:={interface}',
            ]

            if nav_graph_path:
                cmd.extend(['-p', f'nav_graph_path:={nav_graph_path}'])

            for key in [
                'map_translation_x', 'map_translation_y', 'map_scale', 'map_rotation',
                'robot_model', 'dds_config_file', 'offline_battery_threshold'
            ]:
                if key in startup:
                    cmd.extend(['-p', f'{key}:={startup[key]}'])

            if target_robot_name not in self.robots:
                self.robots[target_robot_name] = {}

            try:
                proc = subprocess.Popen(cmd)
                self.robots[target_robot_name]['process'] = proc
                restart_triggered = True
                self.get_logger().info(f"Started new C++ process for {target_robot_name}")

                if nav_graph_path:
                    self.robots[target_robot_name]['nav_graph_path'] = nav_graph_path
            except Exception as e:
                self.get_logger().error(f"Failed to start C++ process: {e}")
                self._send_response(req_id, sn, 'failed', 'RESTART_FAILED', f"进程启动失败: {str(e)}")
                return

        status = 'applied'
        code = 'OK'
        msg_text = '配置已应用'
        if not restart_triggered:
            code = 'OK'
        config_version = payload.get('configVersion')
        self._send_response(
            req_id,
            sn,
            status,
            code,
            msg_text,
            config_version=config_version,
            robot_name=robot_name,
            details={
                'restart_required': restart_needed,
                'restart_triggered': restart_triggered,
                'nav_graph_path': nav_graph_path
            }
        )

    def _send_response(self, req_id, sn, status, code, message, details=None, config_version=None, robot_name=None):
        resp = {
            'reqId': req_id,
            'sn': sn,
            'configVersion': config_version,
            'robot_name': robot_name or sn,
            'status': status,
            'code': code,
            'message': message,
        }
        if details:
            resp['details'] = details
        topic = f"local/{sn}/response"
        try:
            if self.mqtt_client and self.mqtt_connected:
                self.mqtt_client.publish(topic, json.dumps(resp, ensure_ascii=False), qos=2)
                self.get_logger().info(f"Response sent to {topic}: {status}")
        except Exception as e:
            self.get_logger().error(f"Failed to send response: {e}")

def main(args=None):
    rclpy.init(args=args)
    
    node = UnitreeFleetManager()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Cleanup processes
        for name, info in node.robots.items():
            process = info.get('process')
            if process and process.poll() is None:
                process.terminate()
        if node.mqtt_client:
            node.mqtt_client.loop_stop()
            node.mqtt_client.disconnect()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
