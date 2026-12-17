# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# Version affichée sur la page web : à augmenter avant chaque mise à jour OTA
set(PROJECT_VER "0.9.0")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(vban_tx)
