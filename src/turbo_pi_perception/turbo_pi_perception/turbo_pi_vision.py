#!/usr/bin/env python3
"""
Turbo Pi Robot - Complete OpenCV Vision Module
Comprehensive computer vision system for autonomous navigation
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import cv2
import numpy as np
from cv_bridge import CvBridge
import json
import time
from enum import Enum

# ROS2 Message Types
from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import Twist, Point, Pose2D
from std_msgs.msg import String, Float32, Bool, Header
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

class VisionMode(Enum):
    """Different vision processing modes"""
    LANE_FOLLOWING = "lane_following"
    OBJECT_DETECTION = "object_detection" 
    NAVIGATION_ASSIST = "navigation_assist"
    EXPLORATION = "exploration"
    OBSTACLE_AVOIDANCE = "obstacle_avoidance"

class ObjectType(Enum):
    """Detected object types"""
    STOP_SIGN = "stop_sign"
    PERSON = "person"
    OBSTACLE = "obstacle"
    LANE_MARKER = "lane_marker"
    WAYPOINT = "waypoint"
    DOOR = "door"
    STAIRS = "stairs"

class TurboPiVisionNode(Node):
    """
    Complete OpenCV Vision System for Turbo Pi Robot
    
    Features:
    - Lane detection and following
    - Object detection and classification
    - Obstacle recognition
    - Visual navigation assistance
    - Depth estimation
    - Color-based object tracking
    """
    
    def __init__(self):
        super().__init__('turbo_pi_vision')
        
        # Initialize CV Bridge for ROS2 <-> OpenCV conversion
        self.bridge = CvBridge()
        self.current_frame = None
        self.processed_frame = None
        
        # Vision processing state
        self.vision_mode = VisionMode.LANE_FOLLOWING
        self.processing_enabled = True
        self.debug_visualization = True
        
        # Lane following parameters
        self.lane_params = {
            'roi_top': 0.4,           # Region of interest top (fraction of image)
            'roi_bottom': 0.9,        # Region of interest bottom
            'canny_low': 50,          # Canny edge detection low threshold
            'canny_high': 150,        # Canny edge detection high threshold
            'hough_threshold': 30,    # Hough line detection threshold
            'min_line_length': 50,    # Minimum line length
            'max_line_gap': 20,       # Maximum gap between line segments
            'lane_width_pixels': 200, # Expected lane width in pixels
        }
        
        # Object detection parameters
        self.object_params = {
            'stop_sign_color_lower': np.array([0, 100, 100]),    # HSV lower bound for red
            'stop_sign_color_upper': np.array([10, 255, 255]),   # HSV upper bound for red
            'min_contour_area': 500,    # Minimum area for object detection
            'max_contour_area': 50000,  # Maximum area for object detection
        }
        
        # Navigation assistance parameters
        self.nav_params = {
            'obstacle_threshold': 100,   # Pixel count threshold for obstacles
            'depth_estimation_baseline': 0.1,  # Stereo baseline (if using stereo)
            'focal_length': 500,         # Camera focal length in pixels
        }
        
        # Image processing metrics
        self.processing_stats = {
            'fps': 0.0,
            'processing_time': 0.0,
            'frame_count': 0,
            'last_time': time.time()
        }
        
        self.setup_ros_interfaces()
        self.setup_opencv_parameters()
        
        self.get_logger().info("Turbo Pi Vision System initialized")
    
    def setup_ros_interfaces(self):
        """Setup ROS2 publishers, subscribers, and services"""
        
        # QoS profile for reliable image transmission
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            depth=1
        )
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            qos_profile
        )
        
        self.mode_sub = self.create_subscription(
            String,
            '/vision/mode',
            self.mode_callback,
            10
        )
        
        # Publishers - Vision outputs
        self.processed_image_pub = self.create_publisher(
            Image,
            '/vision/processed_image',
            qos_profile
        )
        
        self.lane_cmd_pub = self.create_publisher(
            Twist,
            '/vision/lane_command',
            10
        )
        
        self.detected_objects_pub = self.create_publisher(
            MarkerArray,
            '/vision/detected_objects',
            10
        )
        
        self.navigation_assist_pub = self.create_publisher(
            Twist,
            '/vision/navigation_assist',
            10
        )
        
        # Publishers - Debug and status
        self.vision_status_pub = self.create_publisher(
            String,
            '/vision/status',
            10
        )
        
        self.lane_info_pub = self.create_publisher(
            String,
            '/vision/lane_info',
            10
        )
        
        self.obstacle_warning_pub = self.create_publisher(
            Bool,
            '/vision/obstacle_warning',
            10
        )
        
        # Timer for processing statistics
        self.stats_timer = self.create_timer(1.0, self.publish_statistics)
        
    def setup_opencv_parameters(self):
        """Initialize OpenCV-specific parameters and structures"""
        
        # Declare ROS2 parameters for runtime tuning
        self.declare_parameters(
            namespace='',
            parameters=[
                ('vision.debug_mode', True),
                ('vision.processing_rate', 30.0),
                ('lane.roi_top', 0.4),
                ('lane.roi_bottom', 0.9),
                ('lane.canny_low', 50),
                ('lane.canny_high', 150),
                ('object.min_area', 500),
                ('object.max_area', 50000),
            ]
        )
        
        # Kalman filter for lane tracking (smooth lane following)
        self.lane_kalman = cv2.KalmanFilter(4, 2)
        self.lane_kalman.measurementMatrix = np.array([[1, 0, 0, 0],
                                                       [0, 1, 0, 0]], np.float32)
        self.lane_kalman.transitionMatrix = np.array([[1, 0, 1, 0],
                                                      [0, 1, 0, 1],
                                                      [0, 0, 1, 0],
                                                      [0, 0, 0, 1]], np.float32)
        self.lane_kalman.processNoiseCov = 0.03 * np.eye(4, dtype=np.float32)
        
        # Background subtractor for motion detection
        self.bg_subtractor = cv2.createBackgroundSubtractorMOG2(
            detectShadows=True
        )
        
        # Object tracker
        self.tracked_objects = {}
        self.object_id_counter = 0
        
    def image_callback(self, msg):
        """Main image processing callback"""
        start_time = time.time()
        
        try:
            # Convert ROS Image to OpenCV format
            self.current_frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            if self.current_frame is None:
                return
                
            # Create a copy for processing
            self.processed_frame = self.current_frame.copy()
            
            # Process based on current vision mode
            if self.vision_mode == VisionMode.LANE_FOLLOWING:
                self.process_lane_following()
            elif self.vision_mode == VisionMode.OBJECT_DETECTION:
                self.process_object_detection()
            elif self.vision_mode == VisionMode.NAVIGATION_ASSIST:
                self.process_navigation_assist()
            elif self.vision_mode == VisionMode.OBSTACLE_AVOIDANCE:
                self.process_obstacle_avoidance()
            else:
                # Default: combination of all modes
                self.process_comprehensive_vision()
            
            # Publish processed image
            if self.debug_visualization:
                processed_msg = self.bridge.cv2_to_imgmsg(self.processed_frame, "bgr8")
                processed_msg.header = msg.header
                self.processed_image_pub.publish(processed_msg)
            
            # Update processing statistics
            self.update_processing_stats(start_time)
            
        except Exception as e:
            self.get_logger().error(f"Image processing error: {str(e)}")
    
    def process_lane_following(self):
        """Advanced lane detection and following algorithm"""
        if self.current_frame is None:
            return
            
        height, width = self.current_frame.shape[:2]
        
        # Define region of interest (ROI)
        roi_top = int(height * self.lane_params['roi_top'])
        roi_bottom = int(height * self.lane_params['roi_bottom'])
        roi = self.current_frame[roi_top:roi_bottom, :]
        
        # Convert to grayscale and apply Gaussian blur
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        
        # Edge detection
        edges = cv2.Canny(blurred, 
                         self.lane_params['canny_low'], 
                         self.lane_params['canny_high'])
        
        # Hough line detection
        lines = cv2.HoughLinesP(
            edges,
            rho=1,
            theta=np.pi/180,
            threshold=self.lane_params['hough_threshold'],
            minLineLength=self.lane_params['min_line_length'],
            maxLineGap=self.lane_params['max_line_gap']
        )
        
        # Process detected lines
        left_lines = []
        right_lines = []
        
        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                
                # Calculate slope
                if x2 - x1 == 0:
                    continue
                slope = (y2 - y1) / (x2 - x1)
                
                # Classify lines as left or right based on slope and position
                if slope < -0.3 and x1 < width // 2:  # Left lane
                    left_lines.append(line[0])
                elif slope > 0.3 and x1 > width // 2:  # Right lane
                    right_lines.append(line[0])
        
        # Calculate lane center and steering command
        steering_command = self.calculate_lane_steering(
            left_lines, right_lines, width, roi_top
        )
        
        # Visualize lane detection
        self.visualize_lane_detection(left_lines, right_lines, roi_top)
        
        # Publish lane following command
        self.publish_lane_command(steering_command)
    
    def process_object_detection(self):
        """Comprehensive object detection using color and shape analysis"""
        if self.current_frame is None:
            return
            
        # Convert to HSV for better color detection
        hsv = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2HSV)
        
        detected_objects = []
        
        # Stop sign detection (red color detection)
        stop_signs = self.detect_stop_signs(hsv)
        detected_objects.extend(stop_signs)
        
        # Generic obstacle detection using background subtraction
        obstacles = self.detect_obstacles()
        detected_objects.extend(obstacles)
        
        # People detection using simple motion and shape analysis
        people = self.detect_people()
        detected_objects.extend(people)
        
        # Publish detected objects
        self.publish_detected_objects(detected_objects)
        
        # Visualize detections
        self.visualize_object_detection(detected_objects)
    
    def process_navigation_assist(self):
        """Process visual cues for navigation assistance"""
        if self.current_frame is None:
            return
            
        # Optical flow for motion estimation
        if hasattr(self, 'prev_gray'):
            gray = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2GRAY)
            
            # Calculate optical flow
            flow = cv2.calcOpticalFlowPyrLK(
                self.prev_gray, gray, None, None
            )
            
            # Analyze flow for navigation decisions
            nav_command = self.analyze_optical_flow(flow)
            self.publish_navigation_command(nav_command)
            
        # Store current frame for next iteration
        self.prev_gray = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2GRAY)
    
    def process_obstacle_avoidance(self):
        """Real-time obstacle detection and avoidance"""
        if self.current_frame is None:
            return
            
        # Convert to grayscale
        gray = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2GRAY)
        
        # Background subtraction for moving obstacles
        fg_mask = self.bg_subtractor.apply(self.current_frame)
        
        # Morphological operations to clean up the mask
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_OPEN, kernel)
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, kernel)
        
        # Find contours of obstacles
        contours, _ = cv2.findContours(
            fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        
        obstacle_detected = False
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > self.object_params['min_contour_area']:
                obstacle_detected = True
                
                # Draw obstacle on processed frame
                cv2.drawContours(self.processed_frame, [contour], -1, (0, 0, 255), 2)
                
                # Calculate obstacle position and size
                x, y, w, h = cv2.boundingRect(contour)
                cv2.rectangle(self.processed_frame, (x, y), (x+w, y+h), (0, 0, 255), 2)
                cv2.putText(self.processed_frame, "OBSTACLE", (x, y-10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        
        # Publish obstacle warning
        warning_msg = Bool()
        warning_msg.data = obstacle_detected
        self.obstacle_warning_pub.publish(warning_msg)
    
    def process_comprehensive_vision(self):
        """Run all vision algorithms simultaneously"""
        self.process_lane_following()
        self.process_object_detection()
        self.process_obstacle_avoidance()
    
    def detect_stop_signs(self, hsv_image):
        """Detect stop signs using red color detection"""
        # Create mask for red color
        mask1 = cv2.inRange(hsv_image, 
                           self.object_params['stop_sign_color_lower'],
                           self.object_params['stop_sign_color_upper'])
        
        # Also check for red in upper HSV range
        mask2 = cv2.inRange(hsv_image, 
                           np.array([170, 100, 100]),
                           np.array([180, 255, 255]))
        
        mask = mask1 + mask2
        
        # Morphological operations
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        stop_signs = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if (self.object_params['min_contour_area'] < area < 
                self.object_params['max_contour_area']):
                
                # Check if contour is roughly octagonal (stop sign shape)
                epsilon = 0.02 * cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, epsilon, True)
                
                if len(approx) >= 6:  # Rough octagon
                    x, y, w, h = cv2.boundingRect(contour)
                    stop_signs.append({
                        'type': ObjectType.STOP_SIGN,
                        'bbox': (x, y, w, h),
                        'confidence': 0.8,
                        'center': (x + w//2, y + h//2)
                    })
        
        return stop_signs
    
    def detect_obstacles(self):
        """Generic obstacle detection using various methods"""
        obstacles = []
        
        # Edge-based obstacle detection
        gray = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 100, 200)
        
        # Find contours in edge image
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 1000:  # Minimum size threshold
                x, y, w, h = cv2.boundingRect(contour)
                obstacles.append({
                    'type': ObjectType.OBSTACLE,
                    'bbox': (x, y, w, h),
                    'confidence': 0.6,
                    'center': (x + w//2, y + h//2)
                })
        
        return obstacles
    
    def detect_people(self):
        """Simple people detection using motion and basic shape analysis"""
        people = []
        
        # This is a simplified approach - in real applications, 
        # you might use HOG descriptors or deep learning models
        
        gray = cv2.cvtColor(self.current_frame, cv2.COLOR_BGR2GRAY)
        
        # Simple motion-based detection
        if hasattr(self, 'prev_frame'):
            diff = cv2.absdiff(self.prev_frame, gray)
            _, thresh = cv2.threshold(diff, 25, 255, cv2.THRESH_BINARY)
            
            # Morphological operations
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
            
            contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            for contour in contours:
                area = cv2.contourArea(contour)
                if area > 2000:  # Minimum size for person
                    x, y, w, h = cv2.boundingRect(contour)
                    
                    # Basic aspect ratio check (people are usually taller than wide)
                    aspect_ratio = h / w if w > 0 else 0
                    if 1.5 < aspect_ratio < 4.0:
                        people.append({
                            'type': ObjectType.PERSON,
                            'bbox': (x, y, w, h),
                            'confidence': 0.5,
                            'center': (x + w//2, y + h//2)
                        })
        
        self.prev_frame = gray.copy()
        return people
    
    def calculate_lane_steering(self, left_lines, right_lines, width, roi_offset):
        """Calculate steering command based on detected lane lines"""
        steering_angle = 0.0
        
        if left_lines or right_lines:
            # Calculate average left and right lane positions
            left_x = self.calculate_lane_position(left_lines) if left_lines else None
            right_x = self.calculate_lane_position(right_lines) if right_lines else None
            
            # Calculate lane center
            if left_x is not None and right_x is not None:
                lane_center = (left_x + right_x) / 2
            elif left_x is not None:
                lane_center = left_x + self.lane_params['lane_width_pixels'] / 2
            elif right_x is not None:
                lane_center = right_x - self.lane_params['lane_width_pixels'] / 2
            else:
                lane_center = width / 2  # Default to image center
            
            # Calculate steering angle (proportional control)
            image_center = width / 2
            error = lane_center - image_center
            steering_angle = -error * 0.005  # Proportional gain
            
            # Limit steering angle
            steering_angle = np.clip(steering_angle, -1.0, 1.0)
        
        return steering_angle
    
    def calculate_lane_position(self, lines):
        """Calculate average x position of lane lines"""
        if not lines:
            return None
            
        x_positions = []
        for line in lines:
            x1, y1, x2, y2 = line
            # Use bottom of line (closer to robot)
            if y1 > y2:
                x_positions.append(x1)
            else:
                x_positions.append(x2)
        
        return np.mean(x_positions) if x_positions else None
    
    def analyze_optical_flow(self, flow):
        """Analyze optical flow for navigation decisions"""
        # Placeholder for optical flow analysis
        # In real implementation, this would analyze flow vectors
        # to determine robot motion and environmental structure
        
        nav_command = Twist()
        nav_command.linear.x = 0.2  # Default forward motion
        nav_command.angular.z = 0.0
        
        return nav_command
    
    def visualize_lane_detection(self, left_lines, right_lines, roi_offset):
        """Visualize lane detection results on processed frame"""
        # Draw detected lines
        for line in left_lines:
            x1, y1, x2, y2 = line
            cv2.line(self.processed_frame, 
                    (x1, y1 + roi_offset), (x2, y2 + roi_offset), 
                    (0, 255, 0), 3)
        
        for line in right_lines:
            x1, y1, x2, y2 = line
            cv2.line(self.processed_frame, 
                    (x1, y1 + roi_offset), (x2, y2 + roi_offset), 
                    (0, 255, 0), 3)
        
        # Draw ROI rectangle
        height, width = self.processed_frame.shape[:2]
        roi_top = int(height * self.lane_params['roi_top'])
        roi_bottom = int(height * self.lane_params['roi_bottom'])
        cv2.rectangle(self.processed_frame, 
                     (0, roi_top), (width, roi_bottom), 
                     (255, 0, 0), 2)
    
    def visualize_object_detection(self, detected_objects):
        """Visualize detected objects on processed frame"""
        for obj in detected_objects:
            x, y, w, h = obj['bbox']
            confidence = obj['confidence']
            obj_type = obj['type'].value
            
            # Choose color based on object type
            if obj['type'] == ObjectType.STOP_SIGN:
                color = (0, 0, 255)  # Red
            elif obj['type'] == ObjectType.PERSON:
                color = (255, 0, 0)  # Blue
            else:
                color = (0, 255, 255)  # Yellow
            
            # Draw bounding box
            cv2.rectangle(self.processed_frame, (x, y), (x+w, y+h), color, 2)
            
            # Draw label
            label = f"{obj_type}: {confidence:.2f}"
            cv2.putText(self.processed_frame, label, (x, y-10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    
    def publish_lane_command(self, steering_angle):
        """Publish lane following command"""
        cmd = Twist()
        cmd.linear.x = 0.3  # Forward speed
        cmd.angular.z = steering_angle
        
        self.lane_cmd_pub.publish(cmd)
        
        # Publish lane info for debugging
        lane_info = {
            'steering_angle': steering_angle,
            'timestamp': time.time()
        }
        info_msg = String()
        info_msg.data = json.dumps(lane_info)
        self.lane_info_pub.publish(info_msg)
    
    def publish_detected_objects(self, detected_objects):
        """Publish detected objects as markers for visualization"""
        marker_array = MarkerArray()
        
        for i, obj in enumerate(detected_objects):
            marker = Marker()
            marker.header.frame_id = "camera_link"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Position (estimated from bounding box)
            x, y, w, h = obj['bbox']
            marker.pose.position.x = 1.0  # Estimated distance
            marker.pose.position.y = (x + w/2 - 320) * 0.001  # Lateral offset
            marker.pose.position.z = 0.5
            
            # Scale
            marker.scale.x = 0.3
            marker.scale.y = 0.3
            marker.scale.z = 0.3
            
            # Color based on object type
            if obj['type'] == ObjectType.STOP_SIGN:
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
            elif obj['type'] == ObjectType.PERSON:
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0
            else:
                marker.color.r = 1.0
                marker.color.g = 1.0
                marker.color.b = 0.0
            
            marker.color.a = 0.8
            marker_array.markers.append(marker)
        
        self.detected_objects_pub.publish(marker_array)
    
    def publish_navigation_command(self, nav_command):
        """Publish navigation assistance command"""
        self.navigation_assist_pub.publish(nav_command)
    
    def update_processing_stats(self, start_time):
        """Update and track processing performance statistics"""
        self.processing_stats['processing_time'] = time.time() - start_time
        self.processing_stats['frame_count'] += 1
        
        # Calculate FPS every second
        current_time = time.time()
        if current_time - self.processing_stats['last_time'] >= 1.0:
            self.processing_stats['fps'] = (
                self.processing_stats['frame_count'] / 
                (current_time - self.processing_stats['last_time'])
            )
            self.processing_stats['frame_count'] = 0
            self.processing_stats['last_time'] = current_time
    
    def publish_statistics(self):
        """Publish processing statistics"""
        stats = {
            'fps': self.processing_stats['fps'],
            'processing_time_ms': self.processing_stats['processing_time'] * 1000,
            'vision_mode': self.vision_mode.value,
            'timestamp': time.time()
        }
        
        status_msg = String()
        status_msg.data = json.dumps(stats)
        self.vision_status_pub.publish(status_msg)
    
    def mode_callback(self, msg):
        """Handle vision mode changes"""
        try:
            new_mode = VisionMode(msg.data)
            self.vision_mode = new_mode
            self.get_logger().info(f"Vision mode changed to: {new_mode.value}")
        except ValueError:
            self.get_logger().warn(f"Invalid vision mode: {msg.data}")

def main(args=None):
    """Main function to start the vision system"""
    rclpy.init(args=args)
    
    # Create and run the vision node
    vision_node = TurboPiVisionNode()
    
    try:
        rclpy.spin(vision_node)
    except KeyboardInterrupt:
        vision_node.get_logger().info("Vision system shutting down...")
    finally:
        vision_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()