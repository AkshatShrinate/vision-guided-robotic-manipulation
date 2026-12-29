
import json
import random

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


class DetectObjects(Node):

    def __init__(self):
        super().__init__('detect_objects')

        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image,
            '/overhead_camera/image',
            self.image_callback,
            10
        )

        self.pub = self.create_publisher(
            String, '/detected_objects', 10
        )

        self.registry_pub = self.create_publisher(
            String, '/detected_objects_with_ids', 10
        )

        # Cube color detection
        self.color_ranges = {
            'red': {
                'lower1': (0, 120, 70),
                'upper1': (10, 255, 255),
                'lower2': (170, 120, 70),
                'upper2': (180, 255, 255),
            },
            'blue': {
                'lower1': (100, 120, 70),
                'upper1': (130, 255, 255),
            }
        }

        # Cube IDs are independent from bin IDs
        self.cube_ids = [1, 2, 3, 4]
        self.tracks = {}

        self.max_match_distance = 70
        self.max_missed_frames = 15

        # Black bin detection parameters
        self.black_upper = np.array((180, 180, 80))

        self.get_logger().info(
            'Cube and black-bin detector started'
        )

    def detect_cubes(self, hsv):

        detections = []

        for color, ranges in self.color_ranges.items():

            mask1 = cv2.inRange(
                hsv,
                np.array(ranges['lower1']),
                np.array(ranges['upper1'])
            )

            if 'lower2' in ranges:
                mask2 = cv2.inRange(
                    hsv,
                    np.array(ranges['lower2']),
                    np.array(ranges['upper2'])
                )
                mask = cv2.bitwise_or(mask1, mask2)
            else:
                mask = mask1

            kernel = np.ones((3, 3), np.uint8)

            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, kernel
            )

            contours, _ = cv2.findContours(
                mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:

                area = cv2.contourArea(contour)

                if not 100 < area < 15000:
                    continue

                M = cv2.moments(contour)

                if M['m00'] == 0:
                    continue

                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])

                x, y, w, h = cv2.boundingRect(contour)

                detections.append({
                    'type': 'cube',
                    'color': color,
                    'x': cx,
                    'y': cy,
                    'area': float(area),
                    'bbox': (x, y, w, h)
                })

        return detections

    def detect_bins(self, hsv):

        bins = []

        # Detect dark, low-saturation regions
        mask = cv2.inRange(
            hsv,
            np.array((0, 0, 0)),
            self.black_upper
        )

        kernel = np.ones((5, 5), np.uint8)

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE, kernel
        )

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN, kernel
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        candidates = []

        for contour in contours:

            area = cv2.contourArea(contour)

            if not 250 < area < 10000:
                continue

            x, y, w, h = cv2.boundingRect(contour)

            if w < 15 or h < 15:
                continue

            aspect_ratio = w / float(h)

            if not 0.65 < aspect_ratio < 1.5:
                continue

            M = cv2.moments(contour)

            if M['m00'] == 0:
                continue

            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])

            candidates.append({
                'x': cx,
                'y': cy,
                'area': area,
                'bbox': (x, y, w, h)
            })

        # Largest two suitable black regions are the bins
        candidates.sort(
            key=lambda item: item['area'],
            reverse=True
        )

        selected = []

        for candidate in candidates:

            if all(
                np.hypot(
                    candidate['x'] - item['x'],
                    candidate['y'] - item['y']
                ) > 80
                for item in selected
            ):
                selected.append(candidate)

            if len(selected) == 2:
                break

        # Left bin = ID 1, right bin = ID 2
        selected.sort(key=lambda item: item['x'])

        for index, item in enumerate(selected):

            bins.append({
                'type': 'bin',
                'id': index + 1,
                'color': 'black',
                'x': item['x'],
                'y': item['y'],
                'area': item['area'],
                'bbox': item['bbox']
            })

        return bins

    def update_cube_tracks(self, detections):

        candidates = []

        for track_id, track in self.tracks.items():

            for index, detection in enumerate(detections):

                if track['color'] != detection['color']:
                    continue

                distance = np.hypot(
                    track['x'] - detection['x'],
                    track['y'] - detection['y']
                )

                if distance <= self.max_match_distance:
                    candidates.append(
                        (distance, track_id, index)
                    )

        candidates.sort(key=lambda item: item[0])

        matched_tracks = set()
        matched_detections = set()

        for distance, track_id, index in candidates:

            if track_id in matched_tracks:
                continue

            if index in matched_detections:
                continue

            detection = detections[index]

            self.tracks[track_id].update({
                'x': detection['x'],
                'y': detection['y'],
                'color': detection['color'],
                'bbox': detection['bbox'],
                'missed': 0
            })

            detection['id'] = track_id

            matched_tracks.add(track_id)
            matched_detections.add(index)

        # Age unmatched tracks
        for track_id in list(self.tracks.keys()):

            if track_id not in matched_tracks:
                self.tracks[track_id]['missed'] += 1

            if self.tracks[track_id]['missed'] > self.max_missed_frames:
                del self.tracks[track_id]

        # Assign random available IDs from 1 to 4
        for index, detection in enumerate(detections):

            if index in matched_detections:
                continue

            available_ids = [
                cube_id for cube_id in self.cube_ids
                if cube_id not in self.tracks
            ]

            if not available_ids:
                self.get_logger().warning(
                    'All four cube IDs are occupied'
                )
                continue

            track_id = random.choice(available_ids)

            detection['id'] = track_id

            self.tracks[track_id] = {
                'color': detection['color'],
                'x': detection['x'],
                'y': detection['y'],
                'bbox': detection['bbox'],
                'missed': 0
            }

            self.get_logger().info(
                f"New cube: ID={track_id}, "
                f"color={detection['color']}"
            )

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg, 'bgr8'
        )

        hsv = cv2.cvtColor(
            frame, cv2.COLOR_BGR2HSV
        )

        # Detect cubes and bins separately
        cubes = self.detect_cubes(hsv)
        bins = self.detect_bins(hsv)

        self.update_cube_tracks(cubes)

        registry = []

        # Publish cube detections
        for detection in cubes:

            if 'id' not in detection:
                continue

            track_id = detection['id']
            color = detection['color']

            cx = detection['x']
            cy = detection['y']

            old_msg = String()
            old_msg.data = f'{color}:{cx}:{cy}'
            self.pub.publish(old_msg)

            registry.append({
                'type': 'cube',
                'id': track_id,
                'color': color,
                'pixel_x': cx,
                'pixel_y': cy,
                'visible': True
            })

            x, y, w, h = detection['bbox']

            draw_color = (
                (0, 0, 255) if color == 'red'
                else (255, 0, 0)
            )

            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                draw_color,
                2
            )

            cv2.putText(
                frame,
                f'CUBE ID {track_id} - {color.upper()}',
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                draw_color,
                2
            )

        # Publish bin detections
        for detection in bins:

            track_id = detection['id']

            cx = detection['x']
            cy = detection['y']

            registry.append({
                'type': 'bin',
                'id': track_id,
                'color': 'black',
                'pixel_x': cx,
                'pixel_y': cy,
                'visible': True
            })

            x, y, w, h = detection['bbox']

            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                (0, 255, 0),
                2
            )

            cv2.putText(
                frame,
                f'BIN ID {track_id}',
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )

        registry_msg = String()
        registry_msg.data = json.dumps(registry)

        self.registry_pub.publish(registry_msg)

        cv2.imshow(
            'Cube and Bin Detection',
            frame
        )

        cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    node = DetectObjects()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
