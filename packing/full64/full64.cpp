#define schedule_refit_pack included_reference_pack
#include "optimized_sweep.cpp"
#undef schedule_refit_pack
#include <bitset>
extern "C" __declspec(dllexport) int full64_uncached_pack(const int*codes,int count,int n,const int*d,int L,int W,int*out,uint64_t*ns){
 auto start=std::chrono::steady_clock::now();
 if(!codes||!d||!out||!ns||count<2||count>700||codes[0]!=9003||n<1||n>256||L<1||W<1||L>4096||W>4096)return -1;
 int status=0;int64_t area=0;for(int i=0;i<2*n;i++)if(d[i]<1||d[i]>4096)return -1;
 for(int i=0;i<n;i++)area+=int64_t(d[2*i])*d[2*i+1];
 if(area<=int64_t(L)*W)try{
  refit::RR runner(n,d,L,W);if(runner.seeds.size()>64)return -6;std::bitset<128> visited[5];bool copied[5]={};
  for(int j=1;j<count;j++){
   if(codes[0]>=9003&&codes[j]>=0&&codes[j]<640){
    int g=codes[j]/128,r=(codes[j]%128)/2,rot=codes[j]%2;
    // Square-container axis variants are identical internal constructions.
    // Only reuse after every code of the partner group has been visited.
    int peer=g<4?(g^2):-1;
    if(L==W&&peer>=0&&visited[peer].all()){
     if(!copied[g]){copied[g]=true;runner.missing[g]=runner.missing[peer];runner.areas[g]=runner.areas[peer];
      if(runner.missing[g]>=0){runner.best[g]=runner.best[peer];for(auto &p:runner.best[g]){std::swap(p.x,p.y);std::swap(p.w,p.h);}}
     }
     visited[g].set(codes[j]%128);continue;
    }
    visited[g].set(codes[j]%128);
    if(r>=(int)runner.seeds.size()||(rot&&d[2*runner.seeds[r]]==d[2*runner.seeds[r]+1]))continue;
   }
   status=runner.attempt_refit(codes[j],out);if(status)break;
  }
 }catch(...){status=-3;}
 *ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();return status;
}
