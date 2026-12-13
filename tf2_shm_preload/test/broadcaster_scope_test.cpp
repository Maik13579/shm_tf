// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#include <dlfcn.h>
#include <cstdio>

int main()
{
  // This host has no link dependency on ROS. An RTLD_LOCAL component still
  // needs the real TF2 library in the shim's own lookup scope.
  void * stock = dlopen("libtf2_ros.so", RTLD_NOW | RTLD_NOLOAD);
  if (!stock) {
    std::fprintf(stderr, "TF2 library absent from the preloaded host: %s\n", dlerror());
    return 1;
  }
  dlclose(stock);
}
