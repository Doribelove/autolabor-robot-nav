// Thread-local PMU diagnostics. Enabled counters cover only the NumPy window.
#include <linux/perf_event.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
namespace {
int fds[6]={-1,-1,-1,-1,-1,-1};
uint64_t before_enabled=0,before_running=0;
timespec wall0,cpu0;
rusage usage0;
double delta_us(timespec a,timespec b) {return (b.tv_sec-a.tv_sec)*1e6+(b.tv_nsec-a.tv_nsec)/1e3;}
struct Counts {uint64_t nr,enabled,running,values[6];};
}
extern "C" int metrics_init() {
  const uint32_t types[6]={PERF_TYPE_HARDWARE,PERF_TYPE_HARDWARE,
    PERF_TYPE_HW_CACHE,PERF_TYPE_HW_CACHE,PERF_TYPE_HARDWARE,PERF_TYPE_HARDWARE};
  const uint64_t configs[6]={PERF_COUNT_HW_CPU_CYCLES,PERF_COUNT_HW_INSTRUCTIONS,
    PERF_COUNT_HW_CACHE_L1D | (PERF_COUNT_HW_CACHE_OP_READ<<8) | (PERF_COUNT_HW_CACHE_RESULT_MISS<<16),
    PERF_COUNT_HW_CACHE_L1I | (PERF_COUNT_HW_CACHE_OP_READ<<8) | (PERF_COUNT_HW_CACHE_RESULT_MISS<<16),
    PERF_COUNT_HW_BRANCH_MISSES,PERF_COUNT_HW_CACHE_MISSES};
  for(int i=0;i<6;++i) {
    perf_event_attr a{};a.size=sizeof(a);a.type=types[i];a.config=configs[i];
    a.disabled=1;a.exclude_kernel=1;a.exclude_hv=1;
    if(i==0)a.pinned=1;
    a.read_format=PERF_FORMAT_GROUP|PERF_FORMAT_TOTAL_TIME_ENABLED|PERF_FORMAT_TOTAL_TIME_RUNNING;
    fds[i]=syscall(__NR_perf_event_open,&a,0,-1,i==0?-1:fds[0],0);
    if(fds[i]<0)return -errno;
  }
  return 0;
}
extern "C" int metrics_start() {
  Counts c{};
  if(read(fds[0],&c,sizeof(c))!=sizeof(c))return -1;
  before_enabled=c.enabled;before_running=c.running;
  getrusage(RUSAGE_THREAD,&usage0);
  if(ioctl(fds[0],PERF_EVENT_IOC_RESET,PERF_IOC_FLAG_GROUP))return -2;
  if(ioctl(fds[0],PERF_EVENT_IOC_ENABLE,PERF_IOC_FLAG_GROUP))return -3;
  clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu0);clock_gettime(CLOCK_MONOTONIC,&wall0);
  return 0;
}
extern "C" int metrics_stop(double* out) {
  timespec wall1,cpu1;
  clock_gettime(CLOCK_MONOTONIC,&wall1);clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu1);
  if(ioctl(fds[0],PERF_EVENT_IOC_DISABLE,PERF_IOC_FLAG_GROUP))return -1;
  Counts c{};rusage u;
  if(read(fds[0],&c,sizeof(c))!=sizeof(c)||c.nr!=6)return -2;
  getrusage(RUSAGE_THREAD,&u);
  out[0]=delta_us(wall0,wall1);out[1]=delta_us(cpu0,cpu1);
  for(int i=0;i<6;++i)out[2+i]=static_cast<double>(c.values[i]);
  out[8]=static_cast<double>(c.enabled-before_enabled);
  out[9]=static_cast<double>(c.running-before_running);
  out[10]=static_cast<double>(u.ru_nvcsw-usage0.ru_nvcsw);
  out[11]=static_cast<double>(u.ru_nivcsw-usage0.ru_nivcsw);
  return 0;
}
extern "C" void metrics_close() {for(int& fd:fds){if(fd>=0)close(fd);fd=-1;}}
