# cmake -B mybuild -DCMAKE_TOOLCHAIN_FILE=toolchain_ubuntu.cmake -DTEST=OFF
# cmake --build mybuild 

# 清理旧的编译缓存，防止路径错误
# rm -rf mybuild/debug

cmake -B mybuild/debug \
      -DCMAKE_TOOLCHAIN_FILE=toolchain_ubuntu.cmake \
      -DTEST=OFF \
      -DDEBUG=ON

cmake --build mybuild/debug