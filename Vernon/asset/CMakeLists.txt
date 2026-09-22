add_library(VernonAsset STATIC asset_service.cpp)

target_include_directories(VernonAsset PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
