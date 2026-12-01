# Useful Information & Links

* [Diagrams](https://drive.google.com/drive/folders/1fA9XNmG1f5wXpy7HBZE4U55XSRU75p5d)

## **Locomotion and control**

### **Legged control**

* ROS 1 implementation of legged locomotion control by Qiayuan Liao, combining NMPC and whole-body control: [legged\_control](https://github.com/qiayuanl/legged_control/tree/master)  
  * [Author website](https://qiayuanl.github.io/)  
* Implementation of perceptive locomotion by Qiayuan Liao, incorporating terrain information into NMPC: [legged\_perceptive](https://github.com/qiayuanl/legged_perceptive)  
* Controller implementation template by Qiayuan Liao for legged robots: [legged\_template\_controller](https://github.com/qiayuanl/legged_template_controller)

### **Quadruped ROS 2 controllers**

* ROS 2 quadruped control framework by Legubiao for simulation and hardware: [quadruped\_ros2\_control](https://github.com/legubiao/quadruped_ros2_control)  
  * [ocs2\_quadruped\_controller](https://github.com/legubiao/quadruped_ros2_control/tree/main/controllers/ocs2_quadruped_controller)  
  * [TargetManager.cpp](https://github.com/legubiao/quadruped_ros2_control/blob/5434c58/controllers/ocs2_quadruped_controller/src/control/TargetManager.cpp)  
  * [GaitManager.cpp](https://github.com/legubiao/quadruped_ros2_control/blob/5434c58/controllers/ocs2_quadruped_controller/src/control/GaitManager.cpp)  
  * [WeightedWbc.cpp](https://github.com/legubiao/quadruped_ros2_control/blob/5434c58/controllers/ocs2_quadruped_controller/src/wbc/WeightedWbc.cpp)  
  * [unitree\_guide\_controller](https://github.com/legubiao/quadruped_ros2_control/tree/main/controllers/unitree_guide_controller)  
  * [rl\_quadruped\_controller](https://github.com/legubiao/quadruped_ros2_control/tree/main/controllers/rl_quadruped_controller)  
  * [Issue \#52 — duplicate Pinocchio installations](https://github.com/legubiao/quadruped_ros2_control/issues/52#issuecomment-3648725564)  
* ROS 2 quadruped control framework by carp-x that combines MPC and reinforcement learning controllers: [quad\_control](https://github.com/carp-x/quad_control)  
* Implementation of OCS2 model predictive control by Quangvuisme for MuJoCo simulation: [ocs2\_mujoco](https://github.com/Quangvuisme/ocs2_mujoco)  
* ROS 2 implementation of quadruped NMPC by HexiangZhou for MuJoCo: [Quadruped-Control-OCS2-ROS2](https://github.com/HexiangZhou/Quadruped-Control-OCS2-ROS2)

### **OCS2**

* Optimal control framework by ETH Zürich’s Robotic Systems Lab for solving model predictive control problems: [ocs2](https://github.com/leggedrobotics/ocs2)  
  * [ros2 branch](https://github.com/leggedrobotics/ocs2/tree/ros2)  
  * [installation.md](https://github.com/leggedrobotics/ocs2/blob/ros2/installation.md)  
  * [Documentation](https://leggedrobotics.github.io/ocs2/)  
  * [Pinned revision 88ce706](https://github.com/leggedrobotics/ocs2/tree/88ce706)  
* Robot model and description assets by ETH Zürich’s Robotic Systems Lab for OCS2: [ocs2\_robotic\_assets](https://github.com/leggedrobotics/ocs2_robotic_assets/tree/ros2)  
* ROS 2 port of OCS2 by Legubiao: [ocs2\_ros2 (c6dd394)](https://github.com/legubiao/ocs2_ros2/tree/c6dd394)  
  * [Releases](https://github.com/legubiao/ocs2_ros2/releases)  
  * [Commit 396f31f — ROS Pinocchio packaging](https://github.com/legubiao/ocs2_ros2/commit/396f31f6de83d78cf393ed7c367b2e2bd68d7845)  
* Robot model assets maintained by Legubiao for the OCS2 ROS 2 port: [ocs2\_robotic\_assets (a9bed8e)](https://github.com/legubiao/ocs2_robotic_assets/tree/a9bed8e)  
* Early ROS 2 port of OCS2 by zhengxiang94: [ocs2\_ros2](https://github.com/zhengxiang94/ocs2_ros2)

### **Unitree Guide**

* Model-based quadruped locomotion controller examples by Unitree Robotics: [unitree\_guide](https://github.com/unitreerobotics/unitree_guide)

## **Computational libraries**

### **Pinocchio**

* Rigid-body dynamics library by Stack of Tasks that computes kinematics, dynamics and derivatives: [pinocchio](https://github.com/stack-of-tasks/pinocchio)  
  * [ROS installation](https://github.com/stack-of-tasks/pinocchio#ros)  
  * [Issue \#2504 — Jazzy binary packaging](https://github.com/stack-of-tasks/pinocchio/issues/2504)

### **Coal / HPP-FCL**

* Collision detection library maintained by Coal Library for distance and collision queries: [coal](https://github.com/coal-library/coal)  
  * [Releases](https://github.com/coal-library/coal/releases)

### **qpOASES**

* Quadratic programming solver maintained by COIN-OR that uses an online active-set strategy: [qpOASES](https://github.com/coin-or/qpOASES)  
* Colcon build wrapper by Legubiao for the qpOASES solver: [qpoases\_colcon](https://github.com/legubiao/quadruped_ros2_control/tree/5434c58/libraries/qpoases_colcon)

### **HPIPM**

* Interior-point quadratic programming solver by Gianluca Frison (giaf): [hpipm](https://github.com/giaf/hpipm)

### **BLASFEO**

* Optimized linear algebra library by Gianluca Frison (giaf) for small and medium matrices: [blasfeo](https://github.com/giaf/blasfeo)

### **CppAD / CppADCodeGen**

* C++ automatic differentiation library maintained by COIN-OR: [CppAD](https://github.com/coin-or/CppAD)  
* Automatic differentiation code generator by joaoleal that produces C/C++ source code: [CppADCodeGen](https://github.com/joaoleal/CppADCodeGen)

## **Elevation mapping and traversability**

### **Elevation mapping**

* GPU-accelerated elevation mapping implementation by ETH Zürich’s Robotic Systems Lab for ROS 2: [elevation\_mapping\_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy/tree/ros2)  
  * [Documentation](https://leggedrobotics.github.io/elevation_mapping_cupy/)  
  * [Releases (v2.2.0)](https://github.com/leggedrobotics/elevation_mapping_cupy/releases)  
* Standalone CuPy elevation mapping core by ETH Zürich’s Robotic Systems Lab: [elevation\_mapping\_cupy\_core](https://github.com/leggedrobotics/elevation_mapping_cupy_core)  
* Robot-centric probabilistic elevation mapping implementation maintained by ANYbotics: [elevation\_mapping](https://github.com/ANYbotics/elevation_mapping)  
* ROS 2 Humble port of GPU elevation mapping by IIT’s Dynamic Legged Systems Lab: [elevation\_mapping\_gpu\_ros2](https://github.com/iit-DLSLab/elevation_mapping_gpu_ros2)

### **Grid Map**

* Multi-layer 2.5D grid map library maintained by ANYbotics for terrain representation and filtering: [grid\_map](https://github.com/ANYbotics/grid_map)  
  * [ROS Index](https://index.ros.org/r/grid_map/)

### **Plane segmentation**

* Implementation of terrain plane extraction and convex decomposition by ETH Zürich’s Robotic Systems Lab: [plane\_segmentation](https://github.com/leggedrobotics/elevation_mapping_cupy/tree/ros2/plane_segmentation)  
* ROS 2 port of terrain plane segmentation by GTLIDAR: [plane\_segmentation](https://github.com/GTLIDAR/plane_segmentation)

### **Traversability estimation**

* Implementation of geometric traversability estimation by ETH Zürich’s Robotic Systems Lab using elevation maps: [traversability\_estimation](https://github.com/leggedrobotics/traversability_estimation)  
* ROS 2 port of geometric traversability estimation by Muhammad540: [traversability\_estimation](https://github.com/Muhammad540/traversability_estimation)  
* Implementation of CNN-based terrain traversability estimation by romarcg: [traversability\_estimation](https://github.com/romarcg/traversability_estimation)  
* Implementation of ROS 2 point-cloud traversability and 3D path planning by Maik13579: [traversability\_estimation](https://github.com/Maik13579/traversability_estimation)

## **Visual SLAM and visual-inertial odometry**

### **Cartographer**

* Implementation of real-time SLAM by Google for 2D and 3D mapping: [Documentation](https://google-cartographer.readthedocs.io/en/latest/)

### **ORB-SLAM3**

* Implementation of visual and visual-inertial SLAM by the University of Zaragoza SLAM Lab for monocular, stereo and RGB-D cameras: [ORB\_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)  
* ROS 2 port of ORB-SLAM3 by IannoIITR: [ORB\_SLAM3\_ros2](https://github.com/IannoIITR/ORB_SLAM3_ros2)  
* ROS 2 Jazzy integration of ORB-SLAM3 by gjcliff for the RealSense D435i: [ORB\_SLAM3\_ROS2](https://github.com/gjcliff/ORB_SLAM3_ROS2)

### **VINS**

* Implementation of monocular visual-inertial state estimation by HKUST’s Aerial Robotics Group: [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)  
* Implementation of multi-camera visual-inertial state estimation and pose graph optimization by HKUST’s Aerial Robotics Group: [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion)  
* ROS 2 Jazzy port of VINS-Fusion by cannnnxu: [VINS-Fusion-ROS2-jazzy](https://github.com/cannnnxu/VINS-Fusion-ROS2-jazzy)  
* ROS 2 Jazzy port of VINS-Fusion by ChuangPing (availability unconfirmed): [VINS-fusion-ros2-jazzy](https://github.com/ChuangPing/VINS-fusion-ros2-jazzy)  
* ROS 2 Humble ARM port of VINS-Fusion by JanekDev: [VINS-Fusion-ROS2-humble-arm](https://github.com/JanekDev/VINS-Fusion-ROS2-humble-arm)

### **OpenVINS**

* Filter-based visual-inertial state estimation implementation by the Robot Perception and Navigation Group (rpng): [open\_vins](https://github.com/rpng/open_vins)

### **RTAB-Map**

* ROS 2 graph SLAM framework by IntRoLab for visual and range sensors: [rtabmap\_ros (ros2)](https://github.com/introlab/rtabmap_ros/tree/ros2)

### **Isaac ROS Visual SLAM**

* GPU-accelerated visual-inertial localization and SLAM implementation by NVIDIA: [isaac\_ros\_visual\_slam](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_visual_slam)

## **LiDAR-inertial and LiDAR-inertial-visual odometry**

### **FAST-LIO**

* Implementation of tightly coupled LiDAR-inertial odometry and mapping by HKU’s MARS Lab: [FAST\_LIO](https://github.com/hku-mars/FAST_LIO)  
  * [ROS2 branch](https://github.com/hku-mars/FAST_LIO/tree/ROS2)  
* CUDA-optimized ROS 2 implementation of FAST-LIO by iServeRobotics: [FAST\_LIO\_ROS2](https://github.com/iServeRobotics/FAST_LIO_ROS2)  
* ROS 2 implementation of FAST-LIO mapping by MIT’s SPARK Lab: [spark-fast-lio](https://github.com/MIT-SPARK/spark-fast-lio)  
* ROS 2 implementation of FAST-LIO by rohrschacht with Scan Context loop closure: [FAST\_LIO\_SLAM\_ros2](https://github.com/rohrschacht/FAST_LIO_SLAM_ros2)

### **FAST-LIVO / FAST-LIVO2**

* Implementation of tightly coupled LiDAR-inertial-visual odometry by HKU’s MARS Lab: [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO)  
* Implementation of direct LiDAR-inertial-visual odometry and mapping by HKU’s MARS Lab: [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)  
* ROS 2 port of FAST-LIVO2 by LianjunLiu: [ROS2-FAST-LIVO2](https://github.com/LianjunLiu/ROS2-FAST-LIVO2)  
* ROS 2 port of FAST-LIVO2 by U-AMC for LiDAR, camera and IMU fusion: [FAST-LIVO2-ROS2](https://github.com/U-AMC/FAST-LIVO2-ROS2)

### **Point-LIO**

* Implementation of high-frequency point-wise LiDAR-inertial odometry by HKU’s MARS Lab: [Point-LIO](https://github.com/hku-mars/Point-LIO)  
* Integration of Point-LIO by Unitree Robotics for UniLiDAR: [point\_lio\_unilidar](https://github.com/unitreerobotics/point_lio_unilidar)  
* ROS 2 port of Unitree UniLiDAR Point-LIO by porterclev: [point\_lio\_unilidar\_ros2](https://github.com/porterclev/point_lio_unilidar_ros2)

### **Intel Robotics AI Suite**

* ROS 2 LIO and LIVO integration references by Intel: [LIO/LIVO pipelines](https://developer.robotics.intel.com/2026.3/development-stack/components/navigation/lio-livo-pipelines/index.html)

## **State estimation and sensor processing**

### **Robot localization**

* ROS state estimation implementation maintained by cra-ros-pkg that fuses sensor measurements using EKF and UKF: [robot\_localization](https://github.com/cra-ros-pkg/robot_localization)

### **TF2**

* TF2 tutorials by ROS for coordinate-frame transformations: [Jazzy tutorials](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html)

### **RealSense**

* ROS drivers maintained by IntelRealSense for RealSense depth and stereo cameras: [realsense-ros](https://github.com/IntelRealSense/realsense-ros)

### **Point Cloud Library**

* 3D point-cloud processing library maintained by the Point Cloud Library project: [pcl](https://github.com/PointCloudLibrary/pcl)

### **Image pipeline**

* ROS image processing packages maintained by ros-perception for camera, stereo and depth data: [image\_pipeline](https://github.com/ros-perception/image_pipeline)

## **Path planning and trajectory following**

### **Nav2**

* ROS 2 navigation framework maintained by ros-navigation for planning and control: [navigation2](https://github.com/ros-navigation/navigation2)  
  * [nav2\_smac\_planner](https://index.ros.org/p/nav2_smac_planner/)  
  * [nav2\_regulated\_pure\_pursuit\_controller](https://index.ros.org/p/nav2_regulated_pure_pursuit_controller/)

### **NetworkX**

* Python graph library maintained by the NetworkX development team for graph representation, analysis and pathfinding: [networkx](https://github.com/networkx/networkx)  
  * [Shortest path algorithms](https://networkx.org/documentation/stable/reference/algorithms/shortest_paths.html)  
  * [A\* implementation (source code)](https://networkx.org/documentation/stable/_modules/networkx/algorithms/shortest_paths/astar.html)

### **A\***

* A\* algorithm and heuristic implementation reference by Amit Patel: [A\* reference](https://theory.stanford.edu/~amitp/GameProgramming/)  
* C\# implementation of A\* grid pathfinding by Sebastian Lague: [Pathfinding](https://github.com/SebLague/Pathfinding)

### **D\* Lite**

* Paper by Koenig and Likhachev introducing incremental heuristic search and replanning: [Paper (2002)](https://www.aaai.org/Papers/AAAI/2002/AAAI02-072.pdf)

### **Regulated Pure Pursuit**

* Paper by Macenski et al. presenting regulated pure pursuit for path tracking: [Paper (2023)](https://arxiv.org/abs/2305.20026)

## **ROS 2, hardware and simulation**

### **ROS 2**

* ROS 2 Jazzy distribution documentation by the ROS project: [Jazzy documentation](https://docs.ros.org/en/jazzy/index.html)  
* ROS 2 package maintained by the ROS 2 project for recording and replaying topic data: [rosbag2](https://github.com/ros2/rosbag2)

### **ros2\_control**

* ROS 2 hardware interface and controller management framework maintained by ros-controls: [ros2\_control](https://github.com/ros-controls/ros2_control)  
  * [Jazzy documentation](https://control.ros.org/jazzy/index.html)  
* Integration of ros2\_control with Gazebo maintained by ros-controls: [gz\_ros2\_control](https://github.com/ros-controls/gz_ros2_control)  
  * [gz\_ros2\_control documentation](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)

### **Unitree SDK / Go2**

* ROS 2 interfaces for Unitree robots by Unitree Robotics: [unitree\_ros2](https://github.com/unitreerobotics/unitree_ros2)  
* C++ SDK by Unitree Robotics for robot control and communication: [unitree\_sdk2](https://github.com/unitreerobotics/unitree_sdk2)  
* Go2 robot description and configuration package by Legubiao: [go2\_description](https://github.com/legubiao/quadruped_ros2_control/tree/5434c58/descriptions/unitree/go2_description)

### **Gazebo**

* Robotics simulator maintained by the Gazebo project: [Gazebo Harmonic](https://gazebosim.org/home)  
* Communication bridge by the Gazebo project connecting ROS 2 and Gazebo: [ros\_gz](https://github.com/gazebosim/ros_gz)  
* Gazebo quadruped simulation package by Legubiao: [gz\_quadruped\_playground](https://github.com/legubiao/quadruped_ros2_control/tree/5434c58/libraries/gz_quadruped_playground)

### **MuJoCo**

* Physics engine maintained by Google DeepMind for robotics and dynamic simulation: [mujoco](https://github.com/google-deepmind/mujoco)  
* MuJoCo simulation implementation by Unitree Robotics for Unitree robots: [unitree\_mujoco](https://github.com/unitreerobotics/unitree_mujoco)  
* Fork of Unitree MuJoCo by Legubiao for quadruped control: [unitree\_mujoco](https://github.com/legubiao/unitree_mujoco)

## **Project repositories**

### **EECE5554 Robot Sensing and Navigation**

* Traversability estimation implementation by the EECE5554 Robot Sensing and Navigation project team: [traversability](https://gitlab.com/eece5554_rsn_project/traversability)  
* Implementation of A\* grid-based path planning by ArcKnight01: [AStarTileMap](https://github.com/ArcKnight01/AStarTileMap)

### **EECE5550 Mobile Robotics**

* Implementation of NMPC and whole-body control: [NMPC-WBC-legged-controller](https://github.com/ArcKnight01/NMPC-WBC-legged-controller)

## **Courses**

### **Underactuated Robotics**

* Underactuated robotics and nonlinear control course by Russ Tedrake at MIT: [Course website](https://underactuated.csail.mit.edu/index.html)

### **Documentation**
* Markdown documentation [guide](https://www.markdownguide.org/getting-started/)

## Additional educational resources

### Underactuated Robotics videos and course materials

* [MIT 6.832 — Lecture 1](https://youtu.be/Z8oMbOj9IWM)
* [Full video playlist](https://youtube.com/playlist?list=PL2kJeIXLWepDv2bJCzV1oESH2T2YPMNuV)
* [MIT OpenCourseWare](https://ocw.mit.edu/courses/6-832-underactuated-robotics-spring-2009/)

### Model predictive control

* [MATLAB MPC playlist](https://youtube.com/playlist?list=PLn8PRpmsu08ozoeoXgxPSBKLyd4YEHww8)
* [University of Washington MPC video](https://youtu.be/YwodGM2eoy4)
* [NPTEL IIT Madras MPC playlist](https://youtube.com/playlist?list=PLyqSpQzTE6M91gU9WE5AOMhAkCf6HGbey)
* [Additional MPC playlist](https://youtube.com/playlist?list=PL5TLHZKbMGqAe16Ipyv96uHeJC2gnMTzT)
* [Additional MPC video (AI)](https://youtu.be/npO-H_k6Q-0)

### Path planning

* [MIT path planning playlist](https://youtube.com/playlist?list=PLUl4u3cNGP62Bkdzwe7caTZC7soj7ZYvk)

### Whole-body control

* [Luis Sentis — whole-body control](https://youtu.be/RXT6Q96SRO4)

### Raibert heuristic and gait planning

* [Tutorial: Gait and Trajectory Optimization for Legged Robots](https://youtu.be/KhWuLvb934g)
* [Marc Raibert: Boston Dynamics and the Future of Robotics](https://youtu.be/5VnbBCm_ZyQ)
* [How one-legged robots hop without falling](https://youtu.be/YxXu2G6vRR0)
* [Hopping robot example (source labels conflict: one-legged / two-legged on uneven terrain; verify)](https://youtu.be/w0eAanjqndA)
* [Multi-Rate NMPC for Wall-Supported Bipedal Locomotion of Quadrupedal Robots | IROS 2026](https://youtu.be/N6XwNJ0E9s0)
* [Caterpillar Heuristic for Gait-Free Planning with Multi-legged Robot](https://youtu.be/MXHWPHYrskQ)

### Optimal control and OCS2

* [OCS2 video](https://youtu.be/RYmQN9GbFYg)
* [MIT optimal control course playlist](https://youtube.com/playlist?list=PLZnJoM76RM6Jv4f7E7RnzW4rijTUTPI4u)
* [Locomotion Planning through a Hybrid Bayesian Trajectory Optimization](https://youtu.be/zsxcyD60Sjo)

### Robot learning and TF2

* [Robot Learning 2026 — Lecture 1, ETH Zürich](https://youtu.be/X0k14u6pSxw)
* [TF2 // ROS2 Concepts in Practice](https://youtu.be/9pj10TDc0tg)
