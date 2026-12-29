# FOSSBot Control Interface

Projekt końcowy z przedmiotu Wstęp do Robotyki (ROS 2 Jazzy + FOSSBotEduSim).

## Aktualny stan (Commit 3 - wersja bazowa 3.0 gotowa)
- Szkielet pakietu `ament_python` (`fossbot_control_interface`).
- Węzeł `click_control_node` publikujący `geometry_msgs/msg/Twist` na temat `/cmd_vel`:
  - górna strefa (`FORWARD`): jazda do przodu (`+0.20 m/s`),
  - środkowa strefa martwa (`STOP`): zatrzymanie (`0.00 m/s`),
  - dolna strefa (`BACKWARD`): jazda do tyłu (`-0.20 m/s`).
- Podgląd aktywnej strefy, marker ostatniego kliknięcia, skrót `SPACE` (STOP) oraz bezpieczne zatrzymanie robota przy wyjściu (`q`, `ESC`, przycisk `X` lub `Ctrl+C`).

## Budowanie i uruchomienie (wewnątrz kontenera)

    cd /fossbot_ros2/ws_fossbot
    colcon build --symlink-install --packages-select fossbot_control_interface
    source install/setup.bash
    ros2 run fossbot_control_interface click_control_node
