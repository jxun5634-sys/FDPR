#include "combo_car.h"
extern "C" __declspec(dllexport) int combo_pack_cm(const int* dims,int n,int length,int width,int* out){
    try{
        if(n<1||n>256)return -2;
        std::vector<std::array<int,2>> items;
        for(int i=0;i<n;++i)items.push_back({dims[2*i],dims[2*i+1]});
        combo::Layout layout;
        if(!combo::pack(items,length,width,layout))return 0;
        for(int i=0;i<n;++i)for(int j=0;j<4;++j)out[4*i+j]=layout[i][j];
        return 1;
    }catch(const std::exception& e){fprintf(stderr,"combo error: %s\n",e.what());return -1;}
}
