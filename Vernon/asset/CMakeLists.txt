add_library(VernonAsset STATIC asset_document.cpp asset_service.cpp)

target_include_directories(VernonAsset PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonAsset PUBLIC nlohmann_json::nlohmann_json)
