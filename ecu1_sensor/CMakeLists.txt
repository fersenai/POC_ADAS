# Boilerplate obrigatório do ESP-IDF (ordem exata).
cmake_minimum_required(VERSION 3.16)

# Componente compartilhado com a interface CAN do projeto AEB.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/../common")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ecu1_sensor)
