if(BUILD_LEVEL1)
  add_subdirectory(level1_lidar)
endif()

if(BUILD_LEVEL2)
  add_subdirectory(level2_lidar)
endif()

if(BUILD_LEVEL3)
  add_subdirectory(level3_lidar)
endif()

if(BUILD_LEVEL4)
  add_subdirectory(level4_lidar)
endif()

if(BUILD_LEVEL5)
  add_subdirectory(level5_lidar)
endif()
