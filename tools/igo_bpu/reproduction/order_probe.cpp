// Independent diagnostic helpers; no SDK or vehicle dependencies.
#include <chrono>
#include <sched.h>
extern "C" int current_cpu() { return sched_getcpu(); }
extern "C" void busy_us(double microseconds) {
  using Clock=std::chrono::steady_clock;
  const auto begin=Clock::now();
  while (std::chrono::duration<double,std::micro>(Clock::now()-begin).count()<microseconds)
    asm volatile("" ::: "memory");
}
extern "C" float touch_input(const volatile float* x) {
  float sum=0;
  for(int i=0;i<48*21*5;i+=16)sum+=x[i];
  return sum;
}
extern "C" double timed_cpu_cost(const float* x,float* y) {
  using Clock=std::chrono::steady_clock;
  const auto begin=Clock::now();
  const float w[5]={5.f,1.f,5.f,.04f,.02f};
  for(int n=0;n<48;++n) {
    float sum=0;
    for(int t=0;t<21;++t)for(int c=0;c<5;++c) {
      float v=x[(n*21+t)*5+c];sum+=(v*v)*w[c];
    }
    y[n]=sum;
  }
  return std::chrono::duration<double,std::micro>(Clock::now()-begin).count();
}
