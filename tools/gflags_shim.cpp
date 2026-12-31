// RoboStack's macOS libcartographer_ros registers the flags of offline_node.cpp and node_main.cpp
// under the same names, so cartographer_node aborts at start-up. Preloading this library skips
// the offline_node.cpp registrations. Used by scripts/assignment1/slam_eval.py on macOS only.
#include <cstring>
#define SKIP_OFFLINE(ID, SYMBOL)                                                               \
  extern "C" void real_##ID(void*, const char*, const char*, const char*, void*, void*)        \
      __asm(SYMBOL);                                                                           \
  static void mine_##ID(void* self, const char* name, const char* help, const char* file,      \
                        void* current, void* initial) {                                        \
    if (!std::strstr(file, "offline_node.cpp")) real_##ID(self, name, help, file, current, initial); \
  }                                                                                            \
  __attribute__((used, section("__DATA,__interpose"))) static const void* pair_##ID[2] = {     \
      reinterpret_cast<const void*>(mine_##ID), reinterpret_cast<const void*>(real_##ID)};
SKIP_OFFLINE(0, "__ZN6google14FlagRegistererC1INSt3__112basic_stringIcNS2_11char_traitsIcEENS2_9allocatorIcEEEEEEPKcSA_SA_PT_SC_")
SKIP_OFFLINE(1, "__ZN6google14FlagRegistererC1IbEEPKcS3_S3_PT_S5_")
SKIP_OFFLINE(2, "__ZN6google14FlagRegistererC1IdEEPKcS3_S3_PT_S5_")
