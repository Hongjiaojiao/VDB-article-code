# Proto 生成目标
project(minesystem_proto)

set(hw_proto "${CMAKE_CURRENT_SOURCE_DIR}/minesystem_v1.proto")
set(hw_proto_srcs "${CMAKE_CURRENT_BINARY_DIR}/minesystem_v1.pb.cc")
set(hw_proto_hdrs "${CMAKE_CURRENT_BINARY_DIR}/minesystem_v1.pb.h")
set(hw_grpc_srcs "${CMAKE_CURRENT_BINARY_DIR}/minesystem_v1.grpc.pb.cc")
set(hw_grpc_hdrs "${CMAKE_CURRENT_BINARY_DIR}/minesystem_v1.grpc.pb.h")

add_custom_command(
      OUTPUT "${hw_proto_srcs}" "${hw_proto_hdrs}" "${hw_grpc_srcs}" "${hw_grpc_hdrs}"
      COMMAND ${_PROTOBUF_PROTOC}
      ARGS --grpc_out "${CMAKE_CURRENT_BINARY_DIR}"
        --cpp_out "${CMAKE_CURRENT_BINARY_DIR}"
        -I "${CMAKE_CURRENT_SOURCE_DIR}"
        --plugin=protoc-gen-grpc="${_GRPC_CPP_PLUGIN_EXECUTABLE}"
        "${hw_proto}"
      DEPENDS "${hw_proto}")

# 声明为供后两端链接的库
add_library(ms_grpc_proto ${hw_proto_srcs} ${hw_proto_hdrs} ${hw_grpc_srcs} ${hw_grpc_hdrs})
target_include_directories(ms_grpc_proto PUBLIC "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(ms_grpc_proto PUBLIC ${gRPC_LIBRARIES} protobuf::libprotobuf)
