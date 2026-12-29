import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit.planning import MoveItPy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import GripperCommand
from action_msgs.msg import GoalStatus
import time
import threading
import json

class PickAndPlace(Node):
    def __init__(self):
        super().__init__('pick_and_place')
        self.get_logger().info('Pick and Place Node Started')

        self.moveit = MoveItPy(node_name='moveit_py')
        self.arm = self.moveit.get_planning_component('ur_manipulator')
        self.get_logger().info('Connected to MoveIt2')

        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd'
        )

        self.objects_by_id = {}
        self.task_running = False
        self.task_lock = threading.Lock()
        self.detection_condition = threading.Condition()
        self.detection_version = 0
        self.detected_x = None
        self.detected_y = None
        self.detected_color = None
        self.create_subscription(
            String,
            '/box_world_poses',
            self.detection_callback,
            10
        )

        self.create_subscription(
            String,
            '/pick_command',
            self.command_callback,
            10
        )

        self.joint_velocities = []
        self.create_subscription(
            JointState,
            'joint_states',
            self.joint_state_callback,
            10
        )

    def move_to_pose(self, x, y, z, qx=0.0, qy=1.0, qz=0.0, qw=0.0):
        pose_goal = PoseStamped()
        pose_goal.header.frame_id = 'world'
        pose_goal.pose.position.x = x
        pose_goal.pose.position.y = y
        pose_goal.pose.position.z = z
        pose_goal.pose.orientation.x = qx
        pose_goal.pose.orientation.y = qy
        pose_goal.pose.orientation.z = qz
        pose_goal.pose.orientation.w = qw

        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(
            pose_stamped_msg=pose_goal,
            pose_link='tool0'
        )
        plan_result = self.arm.plan()
        if plan_result:
            self.get_logger().info(f'Executing move to ({x:.2f}, {y:.2f}, {z:.2f})')
            self.moveit.execute(plan_result.trajectory, controllers=[])
            time.sleep(3)
            return True
        else:
            self.get_logger().error(f'Planning failed for ({x:.2f}, {y:.2f}, {z:.2f})')
            return False

    def gripper_command(self, position, max_effort=50.0):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = max_effort

        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Gripper action server unavailable')
            return False

        goal_future = self.gripper_client.send_goal_async(goal)
        goal_done = threading.Event()
        goal_future.add_done_callback(lambda future: goal_done.set())

        if not goal_done.wait(timeout=10.0):
            self.get_logger().error('Timed out waiting for gripper goal')
            return False

        goal_handle = goal_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected')
            return False

        result_future = goal_handle.get_result_async()
        result_done = threading.Event()
        result_future.add_done_callback(lambda future: result_done.set())

        if not result_done.wait(timeout=15.0):
            self.get_logger().error('Timed out waiting for gripper result')
            return False

        result = result_future.result()

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error('Gripper action failed')
            return False

        self.get_logger().info('Gripper action succeeded')
        time.sleep(1.0)
        return True

    def open_gripper(self):
        self.get_logger().info('Opening Gripper')
        self.gripper_command(0.0)

    def close_gripper(self):
        self.get_logger().info('Closing Gripper')
        self.gripper_command(0.95, max_effort=200.0)

    def command_callback(self, msg):
        parts = msg.data.strip().upper().split()

        # Existing manual mode: PICK <cube_id> DROP <bin_id>
        if (
            len(parts) == 4
            and parts[0] == 'PICK'
            and parts[2] == 'DROP'
        ):
            try:
                cube_id = int(parts[1])
                bin_id = int(parts[3])
            except ValueError:
                self.get_logger().error(
                    'Cube ID and bin ID must be integers.'
                )
                return

            if bin_id not in (1, 2):
                self.get_logger().error('Bin ID must be 1 or 2.')
                return

            with self.task_lock:
                if self.task_running:
                    self.get_logger().warn(
                        'Another pick-and-place task is running'
                    )
                    return
                self.task_running = True

            threading.Thread(
                target=self._run_pick_task,
                args=(cube_id, bin_id),
                daemon=True
            ).start()
            return

        # Automatic mode: SORT BLUE 1 RED 2
        if len(parts) == 5 and parts[0] == 'SORT':
            color1 = parts[1].lower()
            color2 = parts[3].lower()

            try:
                bin1 = int(parts[2])
                bin2 = int(parts[4])
            except ValueError:
                self.get_logger().error('Bin IDs must be integers.')
                return

            if bin1 not in (1, 2) or bin2 not in (1, 2):
                self.get_logger().error('Bin IDs must be 1 or 2.')
                return

            if not color1 or not color2 or color1 == color2:
                self.get_logger().error(
                    'Provide two different colors.'
                )
                return

            with self.task_lock:
                if self.task_running:
                    self.get_logger().warn(
                        'Another pick-and-place task is running'
                    )
                    return
                self.task_running = True

            color_bins = {color1: bin1, color2: bin2}

            threading.Thread(
                target=self._run_sort_task,
                args=(color_bins,),
                daemon=True
            ).start()
            return

        # KEEP mode: KEEP BLUE RED 1
        # Keep BLUE on the table and send RED to bin 1.
        if len(parts) == 4 and parts[0] == 'KEEP':
            keep_color = parts[1].lower()
            remove_color = parts[2].lower()

            try:
                bin_id = int(parts[3])
            except ValueError:
                self.get_logger().error('Bin ID must be an integer.')
                return

            if keep_color not in ('red', 'blue') or remove_color not in ('red', 'blue'):
                self.get_logger().error('Colors must be RED or BLUE.')
                return

            if keep_color == remove_color:
                self.get_logger().error('Keep and remove colors must be different.')
                return

            if bin_id not in (1, 2):
                self.get_logger().error('Bin ID must be 1 or 2.')
                return

            with self.task_lock:
                if self.task_running:
                    self.get_logger().warn('Another pick-and-place task is running')
                    return
                self.task_running = True

            color_bins = {remove_color: bin_id}

            self.get_logger().info(
                f'KEEP mode: {keep_color} stays on table; '
                f'{remove_color} goes to bin {bin_id}.'
            )

            threading.Thread(
                target=self._run_sort_task,
                args=(color_bins,),
                daemon=True
            ).start()
            return

        self.get_logger().error(
            'Invalid command. Use PICK 3 DROP 2 or SORT BLUE 1 RED 2'
        )

    def _run_pick_task(self, cube_id, bin_id):
        try:
            self.process_pick_command(cube_id, bin_id)
        except Exception as e:
            self.get_logger().error(
                f'Pick-and-place task failed: {e}'
            )
        finally:
            with self.task_lock:
                self.task_running = False

    def _run_sort_task(self, color_bins):
        attempts = {}
        max_attempts_per_cube = 2
        max_sort_actions = 100
        actions = 0

        # Physical table limits from the world geometry.
        table_x_min, table_x_max = 0.30, 1.10
        table_y_min, table_y_max = -0.40, 0.40

        # Both bins are black. Identify them by position, not color.
        bin_regions = (
            (0.20, 0.40),
            (0.20, -0.40)
        )
        bin_half_width = 0.08

        try:
            self.get_logger().info(
                f'Starting automatic sorting with assignments: {color_bins}'
            )

            while actions < max_sort_actions:
                with self.detection_condition:
                    detected_objects = dict(self.objects_by_id)
                    current_version = self.detection_version

                selected_objects = []

                for cube_id, cube in detected_objects.items():
                    color = str(cube.get('color', '')).lower()
                    x = cube['x']
                    y = cube['y']

                    if color not in color_bins:
                        continue

                    # Ignore anything outside the table footprint.
                    if not (
                        table_x_min <= x <= table_x_max
                        and table_y_min <= y <= table_y_max
                    ):
                        continue

                    # Never pick cubes detected inside either bin.
                    inside_bin = any(
                        abs(x - bin_x) <= bin_half_width
                        and abs(y - bin_y) <= bin_half_width
                        for bin_x, bin_y in bin_regions
                    )
                    if inside_bin:
                        continue

                    if attempts.get(cube_id, 0) < max_attempts_per_cube:
                        selected_objects.append(
                            (cube_id, color, color_bins[color])
                        )

                selected_objects.sort(key=lambda item: item[0])

                if not selected_objects:
                    remaining = []
                    for cube_id, cube in detected_objects.items():
                        color = str(cube.get('color', '')).lower()
                        x, y = cube['x'], cube['y']
                        on_table = (
                            table_x_min <= x <= table_x_max
                            and table_y_min <= y <= table_y_max
                        )
                        in_bin = any(
                            abs(x - bx) <= bin_half_width
                            and abs(y - by) <= bin_half_width
                            for bx, by in bin_regions
                        )
                        if on_table and not in_bin and color in color_bins:
                            remaining.append(cube_id)

                    if remaining:
                        self.get_logger().error(
                            f'Sorting stopped. Cubes still on table but '
                            f'retry limit reached: {sorted(remaining)}'
                        )
                    else:
                        self.get_logger().info(
                            'Automatic sorting complete. No matching cubes '
                            'remain on the table.'
                        )
                    break

                cube_id, color, bin_id = selected_objects[0]
                attempts[cube_id] = attempts.get(cube_id, 0) + 1
                actions += 1

                self.get_logger().info(
                    f'Sorting cube {cube_id} ({color}) into bin {bin_id}. '
                    f'Attempt {attempts[cube_id]}/{max_attempts_per_cube}'
                )

                success = self.process_pick_command(cube_id, bin_id)

                if success:
                    self.get_logger().info(
                        f'Pick sequence returned success for cube {cube_id}. '
                        'Refreshing camera detections.'
                    )
                else:
                    self.get_logger().error(
                        f'Pick sequence failed for cube {cube_id}. '
                        'Will recheck the table before deciding whether to retry.'
                    )

                # Wait for a newer complete camera snapshot.
                with self.detection_condition:
                    updated = self.detection_condition.wait_for(
                        lambda: self.detection_version > current_version,
                        timeout=5.0
                    )

                    if not updated:
                        self.get_logger().error(
                            'No fresh camera detection received within '
                            '5 seconds. Stopping automatic sorting.'
                        )
                        break

            if actions >= max_sort_actions:
                self.get_logger().error(
                    'Reached the safety limit of 100 sorting actions.'
                )

        except Exception as e:
            self.get_logger().error(
                f'Automatic sorting failed: {e}'
            )
        finally:
            with self.task_lock:
                self.task_running = False

    def detection_callback(self, msg):
        try:
            objects = json.loads(msg.data)
            latest_objects = {}

            for obj in objects:
                if all(key in obj for key in ('id', 'x', 'y', 'z', 'color')):
                    cube_id = int(obj['id'])
                    latest_objects[cube_id] = {
                        'color': obj['color'],
                        'x': float(obj['x']),
                        'y': float(obj['y']),
                        'z': float(obj['z'])
                    }

            # Each message is a complete snapshot. Replace old detections.
            with self.detection_condition:
                self.objects_by_id = latest_objects
                self.detection_version += 1
                self.detection_condition.notify_all()

        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as e:
            self.get_logger().error(
                f'Invalid world-coordinate message: {e}'
            )

    def process_pick_command(self, cube_id, bin_id):
        if cube_id not in self.objects_by_id:
            self.get_logger().error(
                f'Cube ID {cube_id} not currently detected'
            )
            return False

        bins = {
            1: (0.2, 0.4),
            2: (0.2, -0.4)
        }

        if bin_id not in bins:
            self.get_logger().error(f'Invalid bin ID: {bin_id}')
            return False

        cube = self.objects_by_id[cube_id]
        cube_x = cube['x']
        cube_y = cube['y']
        bin_x, bin_y = bins[bin_id]

        self.get_logger().info(
            f'PICKING cube {cube_id} at ({cube_x:.3f}, {cube_y:.3f})'
        )

        PRE_GRASP_Z = 0.72
        GRASP_Z = 0.68
        LIFT_Z = 0.72
        QX, QY, QZ, QW = 0.0, 1.0, 0.0, 0.0

        self.open_gripper()

        if not self.move_to_pose(
            cube_x, cube_y, PRE_GRASP_Z, QX, QY, QZ, QW
        ):
            return False

        if not self.move_to_pose(
            cube_x, cube_y, GRASP_Z, QX, QY, QZ, QW
        ):
            return False

        self.close_gripper()

        if not self.move_to_pose(
            cube_x, cube_y, LIFT_Z, QX, QY, QZ, QW
        ):
            return False

        if not self.move_to_pose(
            bin_x, bin_y, LIFT_Z, QX, QY, QZ, QW
        ):
            return False

        self.open_gripper()

        self.get_logger().info(
            f'SUCCESS: Cube {cube_id} placed in bin {bin_id}'
        )
        return True

    def joint_state_callback(self, msg):
        self.joint_velocities = list(msg.velocity) if msg.velocity else []

    def run(self):
        GRASP_Z = 0.68
        PRE_GRASP_Z = 0.72
        LIFT_Z = 0.72
        QX, QY, QZ, QW = 0.0, 1.0, 0.0, 0.0

        self.get_logger().info('Starting Pick and Place')

        self.get_logger().info('Waiting for arm to settle...')
        for i in range(100):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.joint_velocities and all(abs(v) < 0.01 for v in self.joint_velocities):
                self.get_logger().info('Arm settled!')
                break
        else:
            self.get_logger().warn('Arm may not be fully settled, proceeding anyway')

        self.open_gripper()

        self.get_logger().info('Step 0: Moving to home position...')
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(configuration_name='home')
        plan_result = self.arm.plan()
        if plan_result:
            self.moveit.execute(plan_result.trajectory, controllers=[])
            time.sleep(5)
        self.get_logger().info('At home position')

        RED_BIN = (0.2, 0.4)
        BLUE_BIN = (0.2, -0.4)

        OFFSET_X = 0.0
        OFFSET_Y = 0.0

        TABLE_X_MIN, TABLE_X_MAX = 0.25, 0.55
        TABLE_Y_MIN, TABLE_Y_MAX = -0.15, 0.15

        SCAN_POSITIONS = [
            (0.40, 0.0),
            (0.40, 0.08),
            (0.40, -0.08),
            (0.45, 0.0),
            (0.35, 0.0),
            (0.45, 0.08),
            (0.35, -0.08),
            (0.40, 0.04),
            (0.40, -0.04),
            (0.45, -0.08),
        ]
        total_picked = 0
        MAX_ROUNDS = 10
        for scan_round in range(MAX_ROUNDS):
            scan_x, scan_y = SCAN_POSITIONS[scan_round % len(SCAN_POSITIONS)]
            self.get_logger().info(f'=== Scan round {scan_round + 1} ({scan_x:.2f}, {scan_y:.2f}) ===')

            if not self.move_to_pose(scan_x, scan_y, PRE_GRASP_Z, QX, QY, QZ, QW):
                break

            self.detected_x = None
            self.detected_y = None
            self.detected_color = None

            self.get_logger().info('Collecting detections...')
            raw_detections = []
            for i in range(50):
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.detected_x is not None:
                    x, y = self.detected_x, self.detected_y
                    if TABLE_X_MIN <= x <= TABLE_X_MAX and TABLE_Y_MIN <= y <= TABLE_Y_MAX:
                        raw_detections.append((self.detected_color, x, y))
                    self.detected_x = None
                    self.detected_y = None
                    self.detected_color = None

            boxes = []
            for color, x, y in raw_detections:
                found = False
                for box in boxes:
                    if box['color'] == color and abs(box['x'] - x) < 0.05 and abs(box['y'] - y) < 0.05:
                        box['readings'].append((x, y))
                        box['x'] = sum(r[0] for r in box['readings']) / len(box['readings'])
                        box['y'] = sum(r[1] for r in box['readings']) / len(box['readings'])
                        found = True
                        break
                if not found:
                    boxes.append({'color': color, 'x': x, 'y': y, 'readings': [(x, y)]})

            if len(boxes) == 0:
                self.get_logger().info('No more boxes found on table')
                break

            boxes = [b for b in boxes if len(b['readings']) >= 3]
            if len(boxes) == 0:
                self.get_logger().info('No reliable detections (too few readings)')
                break

            self.get_logger().info(f'Found {len(boxes)} boxes:')
            for b in boxes:
                self.get_logger().info(f'  {b["color"]} at ({b["x"]:.3f}, {b["y"]:.3f}) [{len(b["readings"])} readings]')

            boxes.sort(key=lambda b: (b['x'] - scan_x)**2 + (b['y'] - scan_y)**2)

            box = boxes[0]
            color = box['color']
            BOX_X = box['x'] + OFFSET_X
            BOX_Y = box['y'] + OFFSET_Y
            bin_pos = RED_BIN if color == 'red' else BLUE_BIN

            self.get_logger().info(f'--- Picking {color} box at ({BOX_X:.3f}, {BOX_Y:.3f}) ---')

            self.open_gripper()

            if not self.move_to_pose(BOX_X, BOX_Y, PRE_GRASP_Z, QX, QY, QZ, QW):
                continue

            self.detected_x = None
            self.detected_y = None
            self.detected_color = None
            re_readings = []
            for i in range(20):
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.detected_x is not None:
                    if (self.detected_color == color and
                        abs(self.detected_x - BOX_X) < 0.05 and
                        abs(self.detected_y - BOX_Y) < 0.05 and
                        TABLE_X_MIN <= self.detected_x <= TABLE_X_MAX and
                        TABLE_Y_MIN <= self.detected_y <= TABLE_Y_MAX):
                        re_readings.append((self.detected_x, self.detected_y))
                    self.detected_x = None
                    self.detected_y = None
                    self.detected_color = None

            if len(re_readings) >= 3:
                BOX_X = sum(r[0] for r in re_readings) / len(re_readings)
                BOX_Y = sum(r[1] for r in re_readings) / len(re_readings)
                self.get_logger().info(f'Re-detected center: ({BOX_X:.3f}, {BOX_Y:.3f})')
                if not self.move_to_pose(BOX_X, BOX_Y, PRE_GRASP_Z, QX, QY, QZ, QW):
                    continue

            if not self.move_to_pose(BOX_X, BOX_Y, GRASP_Z, QX, QY, QZ, QW):
                continue

            self.close_gripper()

            if not self.move_to_pose(BOX_X, BOX_Y, LIFT_Z, QX, QY, QZ, QW):
                continue

            self.get_logger().info(f'Dropping in {color} bin')
            if not self.move_to_pose(bin_pos[0], bin_pos[1], LIFT_Z, QX, QY, QZ, QW):
                continue

            self.open_gripper()
            time.sleep(1.0)
            total_picked += 1

        self.get_logger().info(f'Done! Picked {total_picked} boxes total')

        self.get_logger().info('Returning home...')
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(configuration_name='home')
        plan_result = self.arm.plan()
        if plan_result:
            self.moveit.execute(plan_result.trajectory, controllers=[])
        self.get_logger().info('Pick and Sort Complete!')

def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
