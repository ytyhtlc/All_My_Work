cmake_minimum_required(VERSION 3.10)
project(c620_bench_msgs)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)

add_message_files(FILES
  MotorState.msg
  MotorStateArray.msg
  BenchStatus.msg
  VirtualMotor.msg
  VirtualBenchStatus.msg
  MetricStat.msg
  BenchMetrics.msg
  BenchEvent.msg
  RecorderStatus.msg
)

add_service_files(FILES
  InjectFault.srv
  DumpIncident.srv
  SetSafetyProfile.srv
)

generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
