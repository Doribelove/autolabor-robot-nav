// Benchmark harness only: calls the unchanged resident executor's public ABI.
#include <chrono>
#include <cstddef>
#include <cmath>
#include <limits>
extern "C" {
int j6m_tensor_input(void*,int,const void*,size_t,char*,size_t);
int j6m_tensor_infer(void*,int,double*,char*,size_t);
int j6m_tensor_output(void*,int,float*,size_t,char*,size_t);
}
using Clock=std::chrono::steady_clock;
static double ms(Clock::time_point a,Clock::time_point b) {
  return std::chrono::duration<double,std::milli>(b-a).count();
}
extern "C" void cpu_cost(const float* x,float* y) {
  const float weights[5]={5.f,1.f,5.f,.04f,.02f};
  for(int n=0;n<48;++n) {
    float cost=0;
    for(int t=0;t<21;++t) for(int c=0;c<5;++c) {
      const float v=x[(n*21+t)*5+c]; cost+=(v*v)*weights[c];
    }
    y[n]=cost;
  }
}
extern "C" int bench_loop(void* ctx,const float* x,float* y,double* times,
    int count,int warmup,int mode,char* error,size_t error_size) {
  for(int i=-warmup;i<count;++i) {
    double vendor=0;
    auto begin=Clock::now();auto after_input=begin;auto after_infer=begin;
    if(mode==0) cpu_cost(x,y);
    else {
      if(j6m_tensor_input(ctx,0,x,48*21*5*sizeof(float),error,error_size))return -1;
      after_input=Clock::now();
      if(j6m_tensor_infer(ctx,2000,&vendor,error,error_size))return -2;
      after_infer=Clock::now();
      if(j6m_tensor_output(ctx,0,y,48,error,error_size))return -3;
    }
    auto end=Clock::now();
    if(i>=0) {
      times[i*5]=ms(begin,end);times[i*5+1]=ms(begin,after_input);
      times[i*5+2]=ms(after_input,after_infer);times[i*5+3]=ms(after_infer,end);
      times[i*5+4]=vendor;
    }
  }
  return 0;
}
