cmake_minimum_required(VERSION 3.8)
project(ra_cuadrupedo_description)

find_package(ament_cmake REQUIRED)

# Modelo, parametros, lanzadores y configuracion de RViz
install(DIRECTORY urdf config launch rviz worlds
  DESTINATION share/${PROJECT_NAME})

# Nodos y herramientas en Python (ros2 run ra_cuadrupedo_description <nombre>)
install(PROGRAMS
  scripts/pose.py
  scripts/contacto_pies.py
  scripts/cinematica_pata.py
  scripts/rodilla_d.py
  scripts/revisar_modelo.py
  DESTINATION lib/${PROJECT_NAME})
# Modulo que comparten los scripts (lee config/robot.yaml)
install(FILES scripts/parametros.py DESTINATION lib/${PROJECT_NAME})

ament_package()
