// Isolated numerical benchmark. No ROS, devices other than the inference API.
#include <chrono>
#include <cstddef>
#include <cstring>
extern "C" {
int j6m_tensor_input(void*,int,const void*,size_t,char*,size_t);
int j6m_tensor_infer(void*,int,double*,char*,size_t);
int j6m_tensor_output(void*,int,float*,size_t,char*,size_t);
void residual_batch(const float*,int,float*);
void residual_callback(int(*)(const float*,float*));
}
using Clock=std::chrono::steady_clock;
static void* resident=nullptr;
static int one_step(const float* x,float* y) {
 char error[1024];double timing=0;
 if(j6m_tensor_input(resident,0,x,8*sizeof(float),error,sizeof(error)))return -1;
 if(j6m_tensor_infer(resident,2000,&timing,error,sizeof(error)))return -2;
 return j6m_tensor_output(resident,0,y,2,error,sizeof(error));
}
extern "C" void bind_residual_bpu(void* context) {resident=context;residual_callback(context?one_step:nullptr);}
extern "C" int bench_response(void* ctx,const float* x,int rows,float* y,double* records,
 int count,int warmup,int bpu,char* error,size_t error_size) {
 for(int i=-warmup;i<count;++i) {
  double vendor=0;auto a=Clock::now(),b=a,c=a;
  if(bpu) {
   if(j6m_tensor_input(ctx,0,x,rows*8*sizeof(float),error,error_size))return -1;
   b=Clock::now();if(j6m_tensor_infer(ctx,2000,&vendor,error,error_size))return -2;
   c=Clock::now();if(j6m_tensor_output(ctx,0,y,rows*2,error,error_size))return -3;
  } else residual_batch(x,rows,y);
  auto d=Clock::now();
  if(i>=0) {auto ms=[](Clock::time_point u,Clock::time_point v){return std::chrono::duration<double,std::milli>(v-u).count();};
   double r[]={ms(a,d),ms(a,b),ms(b,c),ms(c,d),vendor};std::memcpy(records+5*i,r,sizeof(r));}
 }
 return 0;
}
