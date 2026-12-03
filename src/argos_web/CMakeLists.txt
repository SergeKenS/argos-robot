cmake_minimum_required(VERSION 3.8)
project(argos_web)

find_package(ament_cmake REQUIRED)

# Rien à compiler : on installe la page web, son serveur et le fichier de lancement.
install(DIRECTORY web launch DESTINATION share/${PROJECT_NAME})
install(FILES serveur_page.py DESTINATION share/${PROJECT_NAME})

ament_package()
