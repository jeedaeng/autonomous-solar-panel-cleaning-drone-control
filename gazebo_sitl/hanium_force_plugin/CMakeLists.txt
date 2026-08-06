cmake_minimum_required(VERSION 3.10)
project(hanium_jet_force)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(HaniumJetForce SHARED HaniumJetForce.cc)

target_link_libraries(HaniumJetForce
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)
