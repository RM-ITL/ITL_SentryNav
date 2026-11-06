// Test-only LD_PRELOAD shim. Block one selected rmw_publish until the test
// releases it; never install this library or enable it in a production launch.
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include <dlfcn.h>
#include <fcntl.h>
#include <unistd.h>
#include <rmw/rmw.h>

namespace
{
void mark(const std::string & path)
{
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0600);
  if (fd >= 0) {::close(fd);}
}
}  // namespace

extern "C" rmw_ret_t rmw_publish(
  const rmw_publisher_t * publisher, const void * message,
  rmw_publisher_allocation_t * allocation)
{
  using Publish = rmw_ret_t (*)(
    const rmw_publisher_t *, const void *, rmw_publisher_allocation_t *);
  static const auto original = reinterpret_cast<Publish>(::dlsym(RTLD_NEXT, "rmw_publish"));
  if (!original) {return RMW_RET_ERROR;}

  static std::atomic<bool> triggered{false};
  const char * topic = std::getenv("SENTRY_TEST_BLOCK_TOPIC");
  const char * directory = std::getenv("SENTRY_TEST_BLOCK_DIRECTORY");
  if (topic && directory && publisher && publisher->topic_name &&
    std::strcmp(topic, publisher->topic_name) == 0)
  {
    const std::string root(directory);
    if (::access((root + "/arm").c_str(), F_OK) == 0 && !triggered.exchange(true)) {
      mark(root + "/entered");
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      while (::access((root + "/release").c_str(), F_OK) != 0 &&
        std::chrono::steady_clock::now() < deadline)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (::access((root + "/release").c_str(), F_OK) != 0) {mark(root + "/expired");}
      mark(root + "/leaving");
    }
  }
  return original(publisher, message, allocation);
}
