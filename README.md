# FOSSBot Control Interface

Projekt końcowy z przedmiotu Wstęp do Robotyki (ROS 2 Jazzy + FOSSBotEduSim).

## Aktualny stan (Commit 2)
- Szkielet pakietu `ament_python` (`fossbot_control_interface`).
- Węzeł `click_control_node` otwierający okno GUI i publikujący komendy `geometry_msgs/msg/Twist` na temat `/cmd_vel` (kliknięcie powyżej środka: jazda do przodu, poniżej: do tyłu).

## Budowanie i uruchomienie (wewnątrz kontenera)

    cd /fossbot_ros2/ws_fossbot
    colcon build --symlink-install --packages-select fossbot_control_interface
    source install/setup.bash
    ros2 run fossbot_control_interface click_control_node
