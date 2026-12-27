# cmake -B mybuild -DCMAKE_TOOLCHAIN_FILE=toolchain_ubuntu.cmake -DTEST=OFF
# cmake --build mybuild 
cmake -B mybuild/release \
      -DCMAKE_TOOLCHAIN_FILE=toolchain_ubuntu.cmake \
      -DTEST=OFF \
      -DDEBUG=OFF

cmake --build mybuild/release