# FOSSBot Control Interface

Projekt końcowy z przedmiotu Wstęp do Robotyki (ROS 2 Jazzy + FOSSBotEduSim).

## Aktualny stan (Commit 1)
- Szkielet pakietu `ament_python` (`fossbot_control_interface`).
- Węzeł `click_control_node` otwierający okno GUI z linią środkową i logujący strefę kliknięcia (góra / dół).

## Budowanie i uruchomienie (wewnątrz kontenera)

    cd /fossbot_ros2/ws_fossbot
    colcon build --symlink-install --packages-select fossbot_control_interface
    source install/setup.bash
    ros2 run fossbot_control_interface click_control_node
