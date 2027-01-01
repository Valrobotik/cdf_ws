# cdf_ws

Espace de travail ROS 2 (fork de `glcs_ws`).

## Compilation

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Caméra USB

### Dev container

```json
"runArgs": [
    "--device=/dev/video0",
    "--group-add=keep-groups",
    // [...]
]
```

```bash
# Lister les périphériques
v4l2-ctl --list-devices

# Lister les contrôles disponibles
v4l2-ctl -d /dev/video0 --list-ctrls

# Rotation
v4l2-ctl -d /dev/video0 --set-ctrl=rotate=180

# Sinon, retournement horizontal + vertical
v4l2-ctl -d /dev/video0 --set-ctrl=horizontal_flip=1
v4l2-ctl -d /dev/video0 --set-ctrl=vertical_flip=1
```

```bash
ros2 param set /mcc/camera/v4l2_camera rotate 180
```

Pour rendre le réglage permanent, ajouter `"rotate": 180` aux paramètres du
nœud dans `camera.launch.py`. Corriger l'orientation avant de lancer la
calibration.

### Lancer la caméra ZDC

```bash
ros2 launch cdf_bringup camera.launch.py
ros2 run rqt_image_view rqt_image_view /aruco/image

# Vérifier le flux lu par le nœud ArUco
ros2 topic hz /mcc/camera/image_raw
```

La caméra publie dans le namespace `/mcc/camera` avec le frame
`camera_link_optical`, ce qui correspond aux paramètres par défaut du nœud
ArUco.

### Calibrer la caméra

```bash
sudo apt install ros-lyrical-camera-calibration

ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.025 --no-service-check \
  image:=/mcc/camera/image_raw camera:=/mcc/camera
```

```bash
mkdir -p /home/ws/calibration /tmp/calib
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp/calib
cp /tmp/calib/ost.yaml /home/ws/calibration/camera.yaml
```

```bash
ros2 launch cdf_bringup camera.launch.py \
  camera_info_url:=file:///home/ws/calibration/camera.yaml
```

## Raspberry Pi: interface CAN

```bash
# dtparam=spi=on
# dtoverlay=mcp251xfd,spi0-0,interrupt=7,oscillator=40000000

# Outils CAN
sudo apt install can-utils

# Vérifier que le contrôleur est détecté
dmesg | grep -i mcp251xfd
ip link show can0

# Démarrer can0 (500 kbit/s, FD sans BRS)
sudo ip link set can0 up type can bitrate 500000 dbitrate 500000 fd on

# Vérifier / écouter le bus
ip -details link show can0
candump can0

# Arrêter
sudo ip link set can0 down
```

## Lancer les nodes

```bash
# Gazebo + caméra + ArUco + Nav2 + RViz + rqt_image_view
ros2 launch cdf_bringup sim_bringup.launch.py \
  sim:=true stones:=full mission:=box rviz:=true image_view:=true

# Simulation Gazebo (ros2_control via gz_ros2_control)
ros2 launch cdf_bringup bringup.launch.py sim:=true

# Matériel réel (stepper_foc_1_hw sur can0)
ros2 launch cdf_bringup bringup.launch.py sim:=false

# Matériel ros2_control (stepper FOC)
ros2 launch stepper_foc_1_hw stepper_foc_test.launch.py

# Navigation (simulation)
ros2 launch bnav nav.launch.py sim:=true
ros2 launch bnav nav.launch.py sim:=true mission:=box

ros2 launch bnav nav.launch.py sim:=true mission:=box \
    drop_locations:="table;0.25,0.4,0;0.7,0.55,0.785398;0.85,1.0,1.570796;0.25,1.6,0;0.7,1.45,-0.785398"

# Navigation (matériel réel)
ros2 launch bnav nav.launch.py sim:=false
ros2 launch bnav nav.launch.py sim:=false mission:=box

# Navigation avec stub vacuum
ros2 launch bnav nav.launch.py sim:=false mission:=box rviz:=false vacuum_stub:=true

# Nav2 rviz
ros2 run rviz2 rviz2 \
  -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz

# Détection de marqueurs ArUco (simulation)
ros2 launch aruco_pose_estimation aruco_pose_estimation.launch.py sim:=true

# Détection de marqueurs ArUco (matériel réel)
ros2 launch aruco_pose_estimation aruco_pose_estimation.launch.py sim:=false
```

## Pierres

```bash
# Monde complet
ros2 launch cdf_bringup bringup.launch.py sim:=true stones:=full

# Monde allégé
ros2 launch cdf_bringup bringup.launch.py sim:=true stones:=light
```

## Variabilité des positions des boîtes

```bash
# Placement aléatoire
ros2 launch cdf_bringup sim_bringup.launch.py sim:=true mission:=box \
  rviz:=false image_view:=true stones:=full

# Placement déterministe
ros2 launch cdf_bringup sim_bringup.launch.py sim:=true mission:=box \
  rviz:=false image_view:=true stones:=full box_offset:=0 box_yaw:=0

# Random avec seed
ros2 launch cdf_bringup sim_bringup.launch.py sim:=true mission:=box \
  rviz:=false image_view:=true stones:=full box_offset:=0.05 box_yaw:=0.05 box_seed:=123
```

## Priorités de pickups et de dépôts

```bash
# Autre fichier de politique
ros2 launch cdf_bringup sim_bringup.launch.py sim:=true mission:=box \
  rviz:=false image_view:=true stones:=full \
  box_policy:=$HOME/my_box_priorities.yaml

# Sans politique
ros2 launch cdf_bringup sim_bringup.launch.py sim:=true mission:=box \
  rviz:=false image_view:=true stones:=full box_policy:=""
```

## Aspiration (simulation)

```bash
# Prendre la pierre la plus proche (<= 0.25 m)
ros2 service call /vacuum/front std_srvs/srv/SetBool "{data: true}"

# Relâcher
ros2 service call /vacuum/front std_srvs/srv/SetBool "{data: false}"
```

## Ajouter des boîtes ArUco dans Gazebo

```bash
# Modèle Box_Aruco
ros2 run ros_gz_sim create \
  -file "$(ros2 pkg prefix cdf_bringup)/share/cdf_bringup/model/Pierre/model.sdf" \
  -name box1 -x 0.5 -y 0.5 -z 0.055 -R 1.5708

# Autre boîte
ros2 run ros_gz_sim create \
  -file "$(ros2 pkg prefix cdf_bringup)/share/cdf_bringup/model/Pierre/model.sdf" \
  -name box2 -x -0.5 -y 0.5 -z 0.055 -R 1.5708 -Y 1.57
```

## Téléopération (clavier twist, `stamped`)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

## Tester le matériel ros2_control

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo /joint_states

# Bouger les deux articulations des steppers (contrôleur de vitesse)
ros2 topic pub --once /velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, 1.0]}"
```

## Commandes utiles

```bash
ros2 node list
ros2 topic list
ros2 topic echo /cmd_vel
ros2 topic echo /odom
ros2 topic hz /joint_states
```
