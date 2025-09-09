# 🤖 Turbo Pi Autonomous Vision System

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.11-green)](https://opencv.org/)
[![Python](https://img.shields.io/badge/Python-3.10-yellow)](https://python.org/)
[![License](https://img.shields.io/badge/License-MIT-red)](LICENSE)

A comprehensive computer vision system for autonomous robots built with ROS2 and OpenCV, featuring real-time object detection, lane following, and navigation assistance.

## 🌟 Features

- **🎯 Real-time Object Detection**: Stop signs, people, and obstacles
- **🛣️ Lane Following**: Advanced Hough line detection with Kalman filtering  
- **⚡ High Performance**: 30+ FPS processing with 6ms latency
- **🔧 Modular Design**: Easy to extend and customize
- **📊 Live Monitoring**: Real-time performance metrics and debugging
- **🎮 Dynamic Control**: Switch processing modes on-the-fly

## 🚀 Quick Start

### Prerequisites
```bash
# Install ROS2 Humble
sudo apt install ros-humble-desktop
sudo apt install ros-humble-cv-bridge ros-humble-image-tools

# Install Python dependencies  
pip install "numpy<2" "opencv-python<4.12"
```

### Build & Run
```bash
# Clone and build
git clone <your-repo-url>
cd turbo_pi_ws
colcon build
source install/setup.bash

# Start camera feed
ros2 launch turbo_pi_bringup camera_feed.launch.py

# Run vision system (in new terminal)
source install/setup.bash
ros2 run turbo_pi_perception turbo_pi_vision
```

## 📖 Documentation

- **[📋 Complete Documentation](COMPREHENSIVE_DOCUMENTATION.md)**: Detailed technical documentation
- **🏗️ Architecture**: System design and data flow diagrams
- **🔧 API Reference**: Module documentation and code analysis
- **⚙️ Configuration**: Parameter tuning and customization

## 🎯 Usage Examples

### Object Detection Mode
```bash
# Switch to object detection
ros2 topic pub /vision/mode std_msgs/msg/String "data: 'object_detection'"

# View processed output
ros2 run image_tools showimage --ros-args -r image:=/vision/processed_image
```

### Lane Following Mode  
```bash
# Switch to lane following
ros2 topic pub /vision/mode std_msgs/msg/String "data: 'lane_following'"

# Monitor lane commands
ros2 topic echo /vision/lane_command
```

### Performance Monitoring
```bash
# Real-time statistics
ros2 topic echo /vision/status

# Detection results
ros2 topic echo /vision/detected_objects
```

## 📊 Performance

- **Processing Speed**: 30.3 FPS average
- **Latency**: ~6ms per frame
- **CPU Usage**: ~15% (single core)
- **Memory**: ~200MB
- **Detection Accuracy**: 50-80% depending on object type

## 🏗️ Architecture

```
Camera → Image Processing → Vision Engine → Multiple Outputs
   ↓            ↓               ↓              ↓
/dev/video0  OpenCV Algos   ROS2 Node    Topics/Services
```

### Key Components
- **TurboPiVisionNode**: Main processing engine
- **Multi-algorithm Detection**: Color, motion, and edge-based
- **Parameter System**: Runtime configuration
- **Performance Monitor**: Real-time metrics

## 🔧 Configuration

Edit `src/turbo_pi_perception/config/vision_parameters.yaml`:

```yaml
vision_system:
  debug_mode: true
  processing_rate: 30.0
  
camera:
  width: 640
  height: 480
  fps: 30
  
object_detection:
  min_contour_area: 500
  confidence_threshold: 0.5
```

## 📦 Package Structure

```
turbo_pi_ws/
├── src/
│   ├── turbo_pi_perception/     # Core vision processing
│   ├── turbo_pi_bringup/        # Launch configurations  
│   └── turbo_pi_description/    # Robot model
├── COMPREHENSIVE_DOCUMENTATION.md
└── README.md
```

## 🤝 Contributing

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/amazing-feature`)
3. Commit your changes (`git commit -m 'Add amazing feature'`)
4. Push to the branch (`git push origin feature/amazing-feature`)
5. Open a Pull Request

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 🎓 Educational Use

This project demonstrates:
- **Computer Vision**: OpenCV algorithms and image processing
- **ROS2**: Modern robotics middleware and communication
- **Real-time Systems**: Performance optimization and monitoring
- **Software Architecture**: Modular design and clean code practices

Perfect for:
- Robotics courses and projects
- Computer vision learning
- Autonomous systems development
- Portfolio demonstrations

## 📞 Contact

**Adithya Krishnan**
- GitHub: [@adithyakrishnan-55](https://github.com/adithyakrishnan-55)
- LinkedIn: [Adithya Krishnan](https://linkedin.com/in/adithya-krishnan-55)
- Email: adithyakrishnan55@gmail.com

## 🙏 Acknowledgments

- ROS2 Community for excellent robotics framework
- OpenCV Contributors for computer vision tools
- Ubuntu and open source community

---

⭐ **Star this repo if you found it helpful!** ⭐