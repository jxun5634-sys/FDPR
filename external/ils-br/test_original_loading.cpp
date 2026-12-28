// Run from the repository root. Pass the 48 case directories as arguments.
#define ILS_BR_ORIGINAL
#define ILS_BR_TEST
#include "../common/eq_runtime.hpp"
#include "ils_br.cpp"
#include <cassert>
using namespace ils_loading;

static void validate(const vector<It>& inputs,const V& vehicle,const eq::Layout& result) {
    multiset<pair<int,int>> expected;
    for (auto a:inputs) expected.emplace(min(cm(a.w),cm(a.l)),max(cm(a.w),cm(a.l)));
    vector<Box> seen;
    for (auto p:result) {
        Box b{int(lround(p[0]*100)),int(lround(p[1]*100)),cm(p[2]),cm(p[3])};
        auto it=expected.find(minmax(b.w,b.h));
        assert(it!=expected.end());
        expected.erase(it);
        assert(b.x>=0 && b.y>=0 && b.x+b.w<=cm(vehicle.w) && b.y+b.h<=cm(vehicle.l));
        for (auto a:seen)
            assert(b.x+b.w<=a.x || a.x+a.w<=b.x || b.y+b.h<=a.y || a.y+a.h<=b.y);
        seen.push_back(b);
    }
    assert(expected.empty());
}
int main(int argc,char** argv) {
    size_t hits=0;
    Loader pack(314159);
    vector<It> two(2,It{2,2,1});
    V v{100,3,3,1};
    assert(!pack.check({0},0,vector<It>(3,two[0]),v,hits));
    assert(pack.n.area==1 && pack.n.draws==0);
    for (int k=1;k<=2;++k) {
        assert(!pack.check({1,2},0,two,v,hits));
        assert(pack.n.unknown==size_t(k) && pack.n.tp_trials==size_t(4*k)
               && pack.n.bf_trials==size_t(4*k) && pack.n.draws==size_t(2*k));
    }
    assert(!hits && pack.successful.empty());
    V wide{100,4,3,1};
    assert(pack.check({1,2},1,two,wide,hits));
    assert(pack.n.tp_ok==1 && pack.n.bf_calls==2);
    assert(pack.check({1,2},1,two,wide,hits) && hits==1);
    assert(pack.check({2,1},1,two,wide,hits) && hits==1);
    assert(!pack.check({2,1},0,two,v,hits));
    assert(pack.check({3},0,{{1,2,1}},V{100,2,1,1},hits));
    assert(eq::layouts.at(eq::key({3},0))[0][2]==1);
    vector<It> dense(36,It{1.2,.85,1});
    V large{27000,16.1,2.5,10};
    assert(pack.check({4},3,dense,large,hits));
    assert(pack.n.bf_ok==1 && pack.n.draws==pack.n.tp_calls+pack.n.bf_calls);
    validate(dense,large,eq::layouts.at(eq::key({4},3)));
    for (int i=0;i<1000;++i) { double b=pack.beta(); assert(b>.06 && b<.24); }
    set<tuple<int,int,int>> shapes;
    int orders=0,id=5,failed=0;
    for (int k=1;k<argc;++k) {
        D data;
        string base=string(argv[k])+"/";
        assert(load((base+"OrderData_need_3.csv").c_str(),(base+"distance_need_1.csv").c_str(),data));
        for (auto& c:data.c) {
            ++orders;
            assert(c.z<=large.q+E && !c.x.empty());
            if (!shapes.emplace(cm(c.x[0].w),cm(c.x[0].l),int(c.x.size())).second) continue;
            ++id;
            if (!pack.check({id},3,c.x,large,hits)) {
                ++failed;
                cerr<<"unresolved singleton "<<c.x.size()<<" x "<<c.x[0].w<<" x "<<c.x[0].l<<"\n";
            } else validate(c.x,large,eq::layouts.at(eq::key({id},3)));
        }
    }
    cout<<"Fig.5 tests, "<<argc-1<<" cases, "<<orders<<" orders, "<<shapes.size()
        <<" singleton shapes, "<<failed<<" unresolved\n";
    return failed?1:0;
}
