# 주행과 팔 (Mobile Manipulator)

## 왜 주행형 매니퓰레이터가 필요한가

바퀴로 이동만 하는 자율이동로봇(AMR)은 물건을 정해진 위치로 나르지만 스스로 집거나 내려놓지 못하고, 반대로 한 자리에 고정된 로봇팔은 정교하게 물건을 다루지만 작업 반경이 팔 길이에 묶입니다. 실제 작업 현장에서는 이동과 조작을 따로 떼어 둘 수 없기 때문에, 모바일 베이스 위에 로봇팔을 올려 스스로 이동하고 팔을 뻗어 작업까지 마치는 주행형 매니퓰레이터(Mobile Manipulator)가 핵심 구조로 쓰입니다.

다만 주행(SLAM·Nav2)과 팔 제어(MoveIt 2), 그리고 상위 작업 계획은 각각 다루는 좌표계와 제어 주기가 달라 따로 배우면 하나의 시스템으로 묶어 내기가 어렵습니다. 이를 처음부터 하나의 연결된 파이프라인으로 다뤄 봐야 각 요소가 실제로 어떻게 맞물려 돌아가는지 온전히 이해할 수 있습니다.

## 기획 의도

이 저장소는 실제 물리 엔진을 갖춘 MuJoCo 시뮬레이터 위에서 주행형 매니퓰레이터의 전체 흐름을 한 번에 구성하고 검증할 수 있도록 구상했습니다. 바퀴 달린 모바일 베이스에 6축 로봇팔을 올려두고, SLAM으로 지도를 만든 뒤 Nav2로 목표 지점까지 이동하고, MoveIt 2로 팔을 제어해 상자를 집어 옮기는 과정까지 끊김 없이 이어집니다. 마지막에는 자연어 지령을 OpenAI Structured Outputs로 구조화된 작업 계획으로 변환해 실행하는 상위 제어 흐름까지 담아, 센서와 제어기가 지능형 작업 명령과 만나는 지점까지 확인하도록 구성했습니다.

모든 설정과 파라미터는 공식 문서와 공식 데모를 기준으로 작성했습니다. 특히 `mujoco_ros2_control`의 하드웨어 인터페이스와 `BaseVelocityPlugin`, `CameraPlugin`, `Mujoco3dLidarPlugin`, `FreeJointStatePublisherPlugin`의 파라미터 이름은 ROS 2 Jazzy 바이너리 배포판 문서를 그대로 따르므로, 시뮬레이션에서 검증한 제어 구조를 그대로 표준 ROS 2 환경으로 이어 갈 수 있습니다.

---

## 1) 패키지 구성

| 패키지 | 역할 | 핵심 파일 |
| --- | --- | --- |
| `mm_description` | 로봇과 창고 월드의 물리 모델 | `urdf/mm_robot.urdf.xacro`, `mjcf/mobile_manipulator.xml`, `mjcf/warehouse_scene.xml`, `launch/display.launch.py` |
| `mm_bringup` | 시뮬레이션 실행, 컨트롤러와 MuJoCo 플러그인 설정 | `config/controllers.yaml`, `config/mujoco_plugins.yaml`, `launch/sim.launch.py`, `scripts/odometry_tf_broadcaster.py` |
| `mm_navigation` | SLAM Toolbox와 Nav2 설정, 저장된 지도 | `config/slam_toolbox_params.yaml`, `config/nav2_params.yaml`, `launch/slam.launch.py`, `launch/nav2.launch.py`, `maps/warehouse_map.*` |
| `mm_moveit_config` | 6축 팔과 그리퍼의 MoveIt 2 설정, 팔 제어 예제 | `config/mm_robot.srdf`, `config/*.yaml`, `launch/move_group.launch.py`, `scripts/arm_control_demo.py` |
| `mm_task_planner` | 파지·적재 상태 기계, 자연어 지령, 웹 대시보드 | `mm_task_planner/pick_place_node.py`, `llm_task_manager.py`, `web_dashboard.py` |

URDF와 MJCF가 같은 링크·조인트 이름을 공유하도록 맞춰 두었기 때문에, 시뮬레이터가 발행하는 `joint_states`가 별도 변환 없이 그대로 TF 트리로 이어집니다.

---

## 2) 데이터가 흐르는 경로

![주행형 매니퓰레이터 데이터 흐름도](docs/architecture_flow.png)

베이스는 바퀴와 지면 사이의 마찰로 굴러가는 대신, `BaseVelocityPlugin`이 매 물리 스텝마다 free joint의 평면 속도(`vx`, `vy`, `yaw rate`)를 직접 덮어쓰는 구조로 움직입니다. 덕분에 미끄러짐 없이 명령한 속도가 그대로 나오고 팔을 흔들 때 생기는 반작용으로도 베이스가 밀리지 않지만, 반대로 이 속도 제어가 충돌 해석보다 우선하기 때문에 벽에 밀어 넣으면 물리적으로 막히지 않고 통과할 수 있다는 점은 참고해야 합니다.

---

## 3) 준비물

- Ubuntu 24.04
- ROS 2 Jazzy (`/opt/ros/jazzy` 설치 완료)
- Python 3.12
- MuJoCo 렌더링용 OpenGL 환경(데스크톱 세션 또는 EGL)

필요한 ROS 2 패키지:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-mujoco-ros2-control \
  ros-jazzy-mujoco-ros2-control-plugins \
  ros-jazzy-mujoco-3d-lidar \
  ros-jazzy-mujoco-ros2-control-demos \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-moveit \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-nav2-msgs \
  ros-jazzy-moveit-msgs \
  ros-jazzy-control-msgs \
  python3-colcon-common-extensions \
  python3-opencv \
  python3-numpy \
  python3-pydantic \
  python3-yaml
```

자연어 지령까지 실행해 보려면 OpenAI Python SDK와 API 키도 준비해야 합니다.

```bash
pip install --user "pydantic>=2" openai
export OPENAI_API_KEY="sk-..."
export OPENAI_MODEL="gpt-4.1-mini"   # Structured Outputs를 지원하는 모델이면 바꿔도 됩니다
```

Ubuntu 24.04 기본 저장소의 `python3-pydantic`은 1.x 버전이므로 위처럼 사용자 영역에 2.x를 설치해 두면 `llm_task_manager`가 최신 버전을 먼저 불러옵니다. 시스템 파이썬 환경을 그대로 두고 싶다면 별도 virtualenv를 만들어 스크립트를 직접 실행해도 무방합니다.

---

## 4) 빌드

```bash
mkdir -p ~/part1_ws && cd ~/part1_ws
# 이 저장소를 그대로 clone 했거나, src 폴더를 이 위치에 두었다고 가정합니다
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

빌드가 끝나면 아래 명령으로 패키지 다섯 개가 정상 등록되었는지 확인해 보세요.

```bash
ros2 pkg list | grep mm_
```

---

## 5) 실행 순서

### 5-1. 모델만 먼저 보기

시뮬레이터를 띄우기 전에 URDF 형상과 조인트 축, 센서 프레임이 의도대로 잡혔는지부터 확인하는 단계입니다.

```bash
ros2 launch mm_description display.launch.py
```

RViz에서 `joint_state_publisher_gui` 슬라이더로 `arm_joint_1`부터 `arm_joint_6`까지 움직여 보았을 때, 팔과 함께 `lidar_sensor_frame` 및 `camera_color_optical_frame`이 TF로 정상 표시되면 모델 설정이 잘 된 것입니다.

### 5-2. 시뮬레이션 실행

```bash
ros2 launch mm_bringup sim.launch.py
# 창 없이 실행하려면
ros2 launch mm_bringup sim.launch.py headless:=true
```

MuJoCo Simulate 창이 열리고 로봇이 창고 바닥에 안정적으로 서면 다른 터미널을 열어 토픽과 컨트롤러 상태를 점검합니다.

```bash
source install/setup.bash
ros2 topic hz /scan          # 10 Hz 근처
ros2 topic hz /odom          # 200 Hz 근처
ros2 topic echo /joint_states --once
ros2 control list_controllers
```

이때 `joint_state_broadcaster`, `arm_controller`, `gripper_controller`가 모두 `active` 상태여야 하며, 베이스가 잘 움직이는지 보려면 `/cmd_vel`로 속도 명령을 직접 보내 보면 됩니다.

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.4}}" --rate 10
```

### 5-3. 지도 만들기 (SLAM)

```bash
ros2 launch mm_navigation slam.launch.py
```

다른 터미널에서 로봇을 천천히 움직이며 창고 내부를 훑습니다.

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}" --rate 10   # 전진
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}" --rate 10   # 회전
```

RViz에서 `/map`이 그려지는 모습을 보려면 아래 명령을 함께 실행하면 됩니다.

```bash
ros2 launch nav2_bringup rviz_launch.py
```

지도가 충분히 완성되면 파일로 저장해 두는데, 저장된 파일은 `mm_navigation/maps/` 아래의 `warehouse_map.pgm`과 `warehouse_map.yaml`을 덮어쓰며, 만약 창고 배치를 수정했다면 `mm_navigation/scripts/generate_map.py`를 실행해 MJCF에서 바로 지도를 다시 뽑을 수도 있습니다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/part1_ws/src/mm_navigation/maps/warehouse_map
```

### 5-4. 자율주행 (Nav2)

지도 없이 SLAM과 함께 실행할 때는 두 launch를 순서대로 띄웁니다.

```bash
ros2 launch mm_navigation slam.launch.py
ros2 launch mm_navigation nav2.launch.py
```

이미 저장해 둔 지도로 위치를 잡으면서 주행하려면 `map:=` 인자로 지도 경로를 넘겨주면 `map_server`와 `amcl`이 함께 실행되면서 `amcl`이 `map→odom` 변환을 이어줍니다.

```bash
ros2 launch mm_navigation nav2.launch.py \
  map:=$HOME/part1_ws/src/mm_navigation/maps/warehouse_map.yaml
```

목표 지점을 보내 주행이 되는지 확인하려면 아래 액션을 호출해 보세요.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.5, y: 0.0}, orientation: {w: 1.0}}}}"
```

토픽 배선은 Nav2 기본 구성을 그대로 따르므로 `controller_server`와 `behavior_server`가 `cmd_vel_nav`로 낸 명령이 `velocity_smoother`를 거쳐 `cmd_vel_smoothed`로 다듬어진 뒤, 마지막으로 `collision_monitor`를 통해 `/cmd_vel`로 전달됩니다.

### 5-5. 팔 제어 (MoveIt 2)

시뮬레이션이 떠 있는 상태에서 `move_group`을 실행합니다.

```bash
ros2 launch mm_moveit_config move_group.launch.py
```

RViz의 `MotionPlanning` 패널을 보면 `Planning Group`이 `arm`으로 잡혀 있으므로, `Goal State`를 끌어 목표 자세를 만든 뒤 `Plan & Execute`를 누르면 팔이 경로를 계획해 움직입니다.

명령줄 스크립트로 각 기능을 따로 시험해 보고 싶다면 다른 터미널에서 아래처럼 실행할 수 있습니다.

```bash
ros2 run mm_moveit_config arm_control_demo.py ik --x 0.55 --y 0.0 --z 0.72 --rpy 3.14159 0 0
ros2 run mm_moveit_config arm_control_demo.py joint --values 0 1.2 -1.0 0 0.8 0
ros2 run mm_moveit_config arm_control_demo.py pose --x 0.55 --y 0.0 --z 0.70 --rpy 3.14159 0 0
ros2 run mm_moveit_config arm_control_demo.py cartesian --x 0.45 --y 0.0 --z 0.60 --steps 10
ros2 run mm_moveit_config arm_control_demo.py gripper --width 0.035
ros2 run mm_moveit_config arm_control_demo.py demo
```

이 스크립트가 사용하는 MoveIt 2 및 컨트롤러 인터페이스는 아래와 같습니다.

| 목적 | 인터페이스 | 형식 |
| --- | --- | --- |
| 역기구학 한 점 | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` |
| 순기구학 | `/compute_fk` | `moveit_msgs/srv/GetPositionFK` |
| 계획 후 실행 | `/move_action` | `moveit_msgs/action/MoveGroup` |
| 직선 경로 계획 | `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` |
| 계획된 궤적 실행 | `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` |
| 그리퍼 | `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |

### 5-6. 파지와 적재

```bash
ros2 run mm_task_planner pick_place_node
```

노드가 뜨면 서비스 호출로 파지와 적재 동작을 바로 실행할 수 있는데, `pick`을 부르면 `pickup_standoff`로 이동해 상자를 찾은 뒤 위에서 내려와 잡고 들어 올리고, `place`를 부르면 `drop_standoff`로 이동해 내려놓습니다.

```bash
ros2 service call /pick_place/pick std_srvs/srv/Trigger
ros2 service call /pick_place/place std_srvs/srv/Trigger
ros2 service call /pick_place/open_gripper std_srvs/srv/Trigger
```

기본 설정에서는 `FreeJointStatePublisherPlugin`이 보내는 상자의 실제 좌표를 그대로 사용하지만, 카메라로 ArUco 마커를 인식해 위치를 잡도록 바꾸고 싶다면 상자 위에 마커를 붙인 뒤 아래처럼 인자를 주어 실행하면 `camera_info`와 depth 값을 이용해 3D 좌표를 계산합니다.

```bash
ros2 run mm_task_planner pick_place_node --ros-args \
  -p detector:=aruco -p aruco_dictionary:=DICT_4X4_50 -p aruco_marker_size:=0.08
```

### 5-7. 자연어 지령과 대시보드

```bash
ros2 run mm_task_planner llm_task_manager
```

다른 터미널에서 `/task_manager/instruction` 토픽으로 자연어 지령을 보내거나 `--dry-run` 옵션으로 생성되는 계획만 먼저 확인해 볼 수 있습니다.

```bash
ros2 topic pub --once /task_manager/instruction std_msgs/msg/String \
  "{data: 'pick up a box and place it on the drop table'}"

# 실행 없이 계획만 확인
ros2 run mm_task_planner llm_task_manager "pick up a box and place it on the drop table" --dry-run
```

지령을 받으면 `RobotPlan` 스키마(`summary`, `steps`, `needs_clarification`, `clarification_question`)로 작업 목록을 돌려받으며, 각 단계의 `action`은 `navigate`, `pick`, `place`, `open_gripper`, `close_gripper`, `home`, `wait` 중 하나로, `location`은 `config/locations.yaml`에 등록된 이름으로만 제한됩니다. 실행 직전에 코드에서 이름 유효성을 다시 확인하고 `pick`이나 `place` 앞에 이동 단계가 빠져 있으면 자동으로 보완합니다.

브라우저에서 로봇 상태를 보고 지령을 입력하려면 웹 대시보드를 함께 띄우면 됩니다.

```bash
ros2 run mm_task_planner web_dashboard --port 8080
# 브라우저에서 http://localhost:8080
```

대시보드에서는 베이스 위치와 여섯 개 팔 조인트 값, 최근 상태 메시지를 실시간으로 볼 수 있고, 입력창에 문장을 넣으면 `/task_manager/instruction` 토픽으로 바로 전달됩니다.

---

## 6) 설정 파일 지도

| 파일 | 정하는 것 | 바꿀 때 함께 봐야 하는 곳 |
| -- | ----- | -- |
| `mm_description/urdf/*.xacro` | 링크·조인트·센서 프레임, 로봇 치수 | `mjcf/mobile_manipulator.xml`의 같은 값 |
| `mm_description/mjcf/mobile_manipulator.xml` | 질량, 액추에이터 게인, 카메라·라이다 센서 | URDF 조인트 이름과 한계 |
| `mm_description/mjcf/warehouse_scene.xml` | 창고 벽, 작업대, 상자, 장애물 | `mm_navigation/maps/warehouse_map.*` |
| `mm_bringup/config/controllers.yaml` | 제어 주기, 컨트롤러 종류와 조인트 | `mm_moveit_config/config/moveit_controllers.yaml` |
| `mm_bringup/config/mujoco_plugins.yaml` | 베이스 속도, 카메라·라이다 토픽, 상자 자세 발행 | MJCF의 body·site 이름 |
| `mm_navigation/config/nav2_params.yaml` | 비용지도, 플래너·컨트롤러, 속도 제한 | 베이스 최대 속도 |
| `mm_navigation/config/slam_toolbox_params.yaml` | 프레임, 스캔 토픽, 지도 해상도 | `nav2_params.yaml`의 프레임 |
| `mm_moveit_config/config/mm_robot.srdf` | 플래닝 그룹, 홈 자세, 자기충돌 예외 | URDF 링크·조인트 |
| `mm_task_planner/config/locations.yaml` | 이동 지점 좌표, 파지 높이 | `warehouse_scene.xml`의 작업대 높이 |

---

## 7) 검증

이 워크스페이스는 ROS 2 바이너리가 없는 환경에서도 정적 검증이 가능하도록 스크립트와 테스트를 함께 포함하고 있습니다.

```bash
python3 scripts/verify_workspace.py     # 패키지·Python·YAML·XML·URDF·MJCF·교차 검증
python3 -m unittest discover -s tests -v
```

`verify_workspace.py`를 실행하면 다섯 패키지의 빌드 메타데이터와 리소스 파일부터 모든 Python 문법, YAML 파싱, xacro 전개 후의 URDF 트리 및 조인트 한계, MJCF의 액추에이터·텐던·센서 일치 여부, 컨트롤러·SRDF·Nav2 프레임 정합성, 카메라 시선 방향까지 한 번에 점검해 줍니다. 여기에 MuJoCo Python 패키지까지 설치되어 있다면 아래 물리 검증 스크립트로 모델 컴파일, 바닥 정착 안정성, 그리퍼 대칭 동작, 팔 액추에이터 추종 및 상자 파지 좌표 일치 여부까지 직접 확인할 수 있습니다.

```bash
pip install --user mujoco
python3 scripts/check_mjcf_physics.py
```

---

## 8) 한계와 주의

- **실제 시뮬레이터 실행은 이 저장소를 받은 PC에서 확인해야 합니다.** 코드와 물리 모델, 설정 파일 간의 정합성은 모두 검증했지만, GUI 창이 열리고 GPU로 렌더링되는 과정은 실제 실행 환경에 달려 있습니다.
- **베이스가 벽과의 접촉을 무시합니다.** `BaseVelocityPlugin`은 충돌 해석보다 우선해서 매 스텝 속도를 덮어쓰기 때문에 벽에 밀어 넣으면 뚫고 지나갈 수 있으며, 실제 충돌 반응이 필요한 실험이라면 바퀴 조인트를 직접 구동하는 물리 베이스 모델로 바꾸어야 합니다.
- **ArUco 인식과 자연어 지령은 추가 조건이 필요합니다.** 기본 상태에서는 마커 없이도 `FreeJointStatePublisherPlugin` 좌표로 동작하므로 카메라 인식을 시험할 때만 상자 위에 마커를 붙이면 되고, `llm_task_manager` 역시 OpenAI API 키가 없을 때는 종료되지만 서비스와 대시보드는 키 없이도 그대로 사용할 수 있습니다.
- **머리 없는 서버에서 카메라를 쓰려면 EGL이 필요합니다.** `headless:=true` 상태로 카메라 토픽까지 받으려면 `libegl1-mesa` 같은 EGL 라이브러리와 GPU 드라이버가 갖춰져 있어야 합니다.
- **MoveIt 2의 IK는 자세에 따라 실패할 수 있습니다.** 작업대 끝처럼 팔이 닿는 한계 근처에서는 IK 풀이가 막힐 수 있으므로, 이런 경우 `locations.yaml`의 정지 좌표를 조금 조정해 주면 대부분 해결됩니다.

---

## 9) 자주 만나는 문제

| 증상 | 확인할 것 |
| --- | --- |
| 컨트롤러가 `inactive`로 남음 | `ros2 control list_hardware_components`, MuJoCo 창이 떠 있는지, `mujoco_model` 경로가 실제 파일인지 |
| `/scan`이 안 옴 | `ros-jazzy-mujoco-3d-lidar` 설치 여부(확장 `.so` 제공), `mujoco_plugins.yaml`의 `lidar_plugin` 항목, MJCF의 `mujoco.plugin.lidar` 확장과 `lidar_sensor_frame` site |
| TF에서 `odom`이 없음 | `odometry_tf_broadcaster` 노드가 떠 있는지, `/odom`이 발행되는지 |
| Nav2가 `map`을 못 찾음 | SLAM 모드인지 `map:=` 경로를 줬는지, `map_server`가 `active`인지 |
| MoveIt이 시작 후 멈춤 | `monitored_planning_scene` 토픽과 `move_group` 로그, `virtual_joint`의 `odom→base_link` 존재 여부 |
| RViz에서 로봇이 안 보임 | `Fixed Frame`을 `base_link` 또는 `map`으로, `RobotModel`의 토픽이 `/robot_description`인지 |
| 그리퍼가 안 닫힘 | `gripper_controller`가 `active`인지, MJCF의 텐던과 등가 제약, 액추에이터 `ctrlrange` |

---

## 10) 참고한 공식 문서

- `mujoco_ros2_control` (ROS 2 Jazzy): <https://control.ros.org/jazzy/doc/mujoco_ros2_control/doc/index.html>
- `mujoco_ros2_control` 저장소와 데모: <https://github.com/ros-controls/mujoco_ros2_control>
- Nav2 (Jazzy): <https://docs.nav2.org/jazzy/>
- SLAM Toolbox: <https://github.com/SteveMacenski/slam_toolbox>
- MoveIt 2: <https://moveit.picknik.ai/main/index.html>
- MuJoCo XML 참조: <https://mujoco.readthedocs.io/en/stable/XMLreference.html>
- OpenAI Structured Outputs (Python SDK): <https://platform.openai.com/docs/guides/structured-outputs>
# ros2-mujoco-manipulator
