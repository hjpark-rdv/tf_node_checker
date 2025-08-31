import rclpy
from rclpy.node import Node
import subprocess
import time

class OdomSystemAnalyzer(Node):
    """
    A diagnostic tool that uses the shell's `grep` command via subprocess
    to find frame_ids from odom topics, ensuring maximum compatibility.
    """
    def __init__(self):
        super().__init__('odom_system_analyzer')
        self.get_logger().info("🩺 종합 Odom 시스템 분석을 시작합니다 (subprocess + grep)...")
        
        self.analysis_data = {}
        # { 'node_name': {'topics': {'/topic': {'grep_output': []}}} }
        
        self.timer = self.create_timer(2.0, self.run_full_analysis)

    def run_full_analysis(self):
        """Orchestrates the entire analysis process."""
        self.timer.cancel()
        
        self.get_logger().info("1단계: Odom 관련 토픽 및 발행 노드 스캔 중...")
        self.discover_odom_topics()

        if not self.analysis_data:
            self.print_report()
            rclpy.shutdown(); return

        self.get_logger().info("2단계: 'grep' 명령어를 사용하여 각 토픽의 Frame ID 정보 수집 중...")
        self.grep_frame_ids_from_topics()
        
        self.get_logger().info("3단계: 최종 진단 보고서 생성 중...")
        self.print_report()
        rclpy.shutdown()

    def discover_odom_topics(self):
        """Finds all nodes and the odom topics they publish."""
        nodes_and_namespaces = self.get_node_names_and_namespaces()
        for node_name, namespace in nodes_and_namespaces:
            if node_name == self.get_name(): continue
            publishers = self.get_publisher_names_and_types_by_node(node_name, namespace)
            full_node_name = namespace + node_name if namespace != '/' else node_name
            for topic_name, msg_types in publishers:
                if 'odom' in topic_name and 'nav_msgs/msg/Odometry' in msg_types:
                    if full_node_name not in self.analysis_data:
                        self.analysis_data[full_node_name] = {'topics': {}}
                    if topic_name not in self.analysis_data[full_node_name]['topics']:
                        self.analysis_data[full_node_name]['topics'][topic_name] = {'grep_output': []}

    def grep_frame_ids_from_topics(self):
        """
        Uses subprocess to run 'ros2 topic echo | grep' for each topic.
        """
        all_topics_to_check = set()
        for node_data in self.analysis_data.values():
            all_topics_to_check.update(node_data['topics'].keys())

        for topic_name in all_topics_to_check:
            try:
                # Build the shell command
                command = f"ros2 topic echo --once --no-daemon {topic_name} | grep frame_id"
                # Execute the command with a timeout
                result = subprocess.run(
                    command,
                    shell=True,
                    capture_output=True,
                    text=True,
                    timeout=2.0 # Wait max 2 seconds for a message
                )
                
                output_lines = []
                if result.returncode == 0 and result.stdout:
                    output_lines = [line.strip() for line in result.stdout.strip().split('\n')]

                # Store the result
                for node_data in self.analysis_data.values():
                    if topic_name in node_data['topics']:
                        node_data['topics'][topic_name]['grep_output'] = output_lines

            except subprocess.TimeoutExpired:
                # This topic didn't publish within the timeout
                pass
            except Exception as e:
                self.get_logger().error(f"Error processing topic {topic_name}: {e}")

    def print_report(self):
        """Formats and prints the final report."""
        self.get_logger().info("\n" + "="*70)
        self.get_logger().info("              🩺 종합 Odom 시스템 진단 보고서 (grep 스타일)")
        self.get_logger().info("="*70)
        self.get_logger().info("\n--- 📰 1. 'odom' 관련 토픽 발행 노드 및 Frame IDs ---")
        if not self.analysis_data: self.get_logger().info("   (발견된 노드 없음)")
        else:
            for node_name, data in sorted(self.analysis_data.items()):
                self.get_logger().info(f"▶ 노드: {node_name}")
                for topic_name, content in data['topics'].items():
                    self.get_logger().info(f"  └─ 발행 토픽: {topic_name}")
                    if content['grep_output']:
                        for line in content['grep_output']: self.get_logger().info(f"    └─ {line}")
                    else: self.get_logger().warn("    └─ (2초 내에 메시지를 수신하지 못했습니다)")
        self.get_logger().info("\n--- 🏛️ 2. `/tf` 토픽 발행 노드 (TF 공식 발표) ---")
        tf_publishers = sorted([info.node_name for info in self.get_publishers_info_by_topic('/tf')])
        if not tf_publishers: self.get_logger().info("   (발견된 노드 없음)")
        else:
            for node_name in tf_publishers: self.get_logger().info(f"  - {node_name}")
        self.get_logger().info("\n--- 💡 3. 자동 분석 및 권장 사항 ---")
        potential_raw_nodes = [node for node in tf_publishers if 'controller' in node or 'diff_drive' in node]
        if potential_raw_nodes:
            self.get_logger().warn("❌ 경고: TF 충돌 가능성이 있습니다!")
            for node in potential_raw_nodes: self.get_logger().warn(f"   - {node} 노드가 /tf를 발행하고 있습니다.")
            self.get_logger().warn("   => 해당 노드의 설정에서 'publish_odom_tf'를 'false'로 변경하세요.")
        else: self.get_logger().info("✅ 양호: TF 충돌을 유발할 수 있는 명백한 문제는 발견되지 않았습니다.")
        self.get_logger().info("\n" + "="*70)

def main(args=None):
    rclpy.init(args=args)
    analyzer_node = OdomSystemAnalyzer()
    try: rclpy.spin(analyzer_node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if rclpy.ok() and analyzer_node.impl: analyzer_node.destroy_node()

if __name__ == '__main__':
    main()
