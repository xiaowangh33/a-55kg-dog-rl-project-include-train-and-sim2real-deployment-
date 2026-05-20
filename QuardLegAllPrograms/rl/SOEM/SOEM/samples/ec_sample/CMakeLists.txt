add_executable(ec_sample ec_sample.c)
add_executable(ec_sample_motor ec_sample_motor.c)
add_executable(ec_sample_motor_true ec_sample_motor_true.c)
add_executable(ec_sample_sea ec_sample_sea.c)
add_executable(ec_sample_sea_true ec_sample_sea_true.c)
add_executable(ec_sample_sea_three ec_sample_sea_three.c)
add_executable(ec_sample_sea_three_up_down ec_sample_sea_three_up_down.c)

target_link_libraries(ec_sample soem)
target_link_libraries(ec_sample_motor soem m)
target_link_libraries(ec_sample_motor_true soem m pthread)
target_link_libraries(ec_sample_sea soem m)
target_link_libraries(ec_sample_sea_true soem m)
target_link_libraries(ec_sample_sea_three soem m pthread)
target_link_libraries(ec_sample_sea_three_up_down soem m)

# 设置包含目录，以便找到 soem_utlity.h
target_include_directories(ec_sample_sea PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

install(TARGETS ec_sample DESTINATION bin)
install(TARGETS ec_sample_motor DESTINATION bin)
install(TARGETS ec_sample_motor_true DESTINATION bin)
install(TARGETS ec_sample_sea DESTINATION bin)
install(TARGETS ec_sample_sea_true DESTINATION bin)
install(TARGETS ec_sample_sea_three DESTINATION bin)
install(TARGETS ec_sample_sea_three_up_down DESTINATION bin)
