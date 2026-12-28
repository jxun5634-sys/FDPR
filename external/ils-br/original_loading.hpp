#pragma once
// Dominguez et al. (JORS 2016), Fig. 5. Industrial unrestricted, rotatable
// rectangles. This file has no dependency on the FDPR packing library.
#include <unordered_set>
#include <tuple>
#include <cstdio>
namespace ils_loading {
struct Item { int w,h; };
struct Box { int x,y,w,h; };
using Layout = vector<Box>;
inline int cm(double m) {
    int n = int(lround(100*m));
    if (n<=0 || abs(n-100*m)>1e-8) throw invalid_argument("expected positive integer cm");
    return n;
}
inline int overlap(int a,int b,int c,int d) { return min(b,d)-max(a,c); }

// Lodi et al. Touching Perimeter. For a fixed item, maximizing contact
// length also maximizes its fraction of perimeter in contact. Enumerate
// stable bottom-left positions at wall/box coordinates in both orientations.
inline int contact(const Box& p,const Layout& placed,int W,int H) {
    bool left=p.x==0, below=p.y==0;
    int score=(int(left)+int(p.x+p.w==W))*p.h+(int(below)+int(p.y+p.h==H))*p.w;
    for (const Box& q:placed) {
        int dx=overlap(p.x,p.x+p.w,q.x,q.x+q.w);
        int dy=overlap(p.y,p.y+p.h,q.y,q.y+q.h);
        if (dx>0 && dy>0) return -1;
        if (dx==0 && dy>0) {
            score+=dy;
            left |= p.x==q.x+q.w;
        }
        if (dy==0 && dx>0) {
            score+=dx;
            below |= p.y==q.y+q.h;
        }
    }
    return left && below ? score : -1;
}
inline void insert_edge(vector<int>& v,int x) {
    auto i=lower_bound(v.begin(),v.end(),x);
    if (i==v.end() || *i!=x) v.insert(i,x);
}
struct Draw {
    mt19937& engine;
    geometric_distribution<int> rank;
    int operator()(int n) {
        if (n<=0) throw logic_error("empty candidate list");
        if (n==1) return 0;
        int i;
        do i=rank(engine); while(i>=n);
        return i;
    }
};
inline bool tp(vector<Item> items,int W,int H,Draw& draw,Layout& placed) {
    // items initially sorted by nonincreasing area. Equal contact is
    // resolved by lower y, lower x, then the order's supplied orientation.
    vector<int> xs{0},ys{0};
    while (!items.empty()) {
        eq::checkpoint();
        int k=draw(int(items.size()));
        Item a=items[k];
        int score=-1;
        Box best{};
        for (int y:ys) for (int x:xs) {
            for (int turn=0;turn<(a.w==a.h?1:2);++turn) {
                Box b{x,y,turn?a.h:a.w,turn?a.w:a.h};
                if (x+b.w>W || y+b.h>H) continue;
                int s=contact(b,placed,W,H);
                if (s>score) { best=b; score=s; }
            }
        }
        if (score<0) return false;
        placed.push_back(best);
        insert_edge(xs,best.x+best.w);
        insert_edge(ys,best.y+best.h);
        items.erase(items.begin()+k);
    }
    return true;
}

// Burke et al. Best Fit, leftmost variant. Fill the lowest gap with a
// biased choice from the widest fitting items. A gap with no fit rises
// to its lower neighbor and is merged before the next choice.
inline bool bf(vector<Item> items,int W,int H,Draw& draw,Layout& placed) {
    struct Level { int x,w,y; };
    struct Choice { int index,w,h; };
    vector<Level> skyline{{0,W,0}};
    vector<Choice> candidates;
    while (!items.empty()) {
        eq::checkpoint();
        int i=int(min_element(skyline.begin(),skyline.end(),
            [](Level a,Level b){return a.y<b.y;})-skyline.begin());
        Level gap=skyline[i];
        if (gap.y>=H) return false;
        candidates.clear();
        for (int k=0;k<int(items.size());++k) {
            Item a=items[k];
            if (a.h>a.w) swap(a.w,a.h);
            if (a.w>gap.w || a.h>H-gap.y) swap(a.w,a.h);
            if (a.w<=gap.w && a.h<=H-gap.y) candidates.push_back({k,a.w,a.h});
        }
        if (candidates.empty()) {
            if (skyline.size()==1) return false;
            skyline[i].y=min(i>0?skyline[i-1].y:H,i+1<int(skyline.size())?skyline[i+1].y:H);
        } else {
            stable_sort(candidates.begin(),candidates.end(),
                        [](Choice a,Choice b){return a.w>b.w;});
            Choice z=candidates[draw(int(candidates.size()))];
            placed.push_back({gap.x,gap.y,z.w,z.h});
            items.erase(items.begin()+z.index);
            skyline[i]={gap.x,z.w,gap.y+z.h};
            if (z.w<gap.w) skyline.insert(skyline.begin()+i+1,{gap.x+z.w,gap.w-z.w,gap.y});
        }
        for (int j=int(skyline.size())-1;j>0;--j) {
            if (skyline[j-1].y!=skyline[j].y) continue;
            skyline[j-1].w+=skyline[j].w;
            skyline.erase(skyline.begin()+j);
        }
    }
    return true;
}

struct Loader {
    mt19937 engine; // separate from the routing stream
    unordered_set<string> successful;
    struct Counts {
        size_t queries=0,packed=0,unknown=0,area=0,tp_calls=0,bf_calls=0,
               tp_trials=0,bf_trials=0,tp_ok=0,bf_ok=0,interrupted=0,draws=0;
    } n;
    explicit Loader(unsigned seed) {
        seed_seq init{seed,0x494c5342u};
        engine.seed(init);
    }
    ~Loader() {
        if (eq::enabled)
            fprintf(stderr,"ILS_BR_TP_BF_V1 %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu\n",
                n.queries,n.packed,n.unknown,n.area,n.tp_calls,n.bf_calls,
                n.tp_trials,n.bf_trials,n.tp_ok,n.bf_ok,n.interrupted,n.draws);
    }
    double beta() {
        uniform_real_distribution<double> uniform(.06,.24);
        double b;
        do b=uniform(engine); while (!(b>.06 && b<.24));
        ++n.draws;
        return b;
    }
    bool attempt(bool first,const vector<Item>& items,int W,int H,Layout& out) {
        // A fresh beta for each heuristic call, held for at most 2n trials.
        ++(first?n.tp_calls:n.bf_calls);
        Draw draw{engine,geometric_distribution<int>(beta())};
        for (size_t j=0;j<2*items.size();++j) {
            ++(first?n.tp_trials:n.bf_trials);
            out.clear();
            if (first?tp(items,W,H,draw,out):bf(items,W,H,draw,out)) {
                ++(first?n.tp_ok:n.bf_ok);
                return true;
            }
        }
        return false;
    }
    bool check(const vector<int>& order,int v,const vector<It>& raw,const V& truck,size_t& hits) {
        eq::checkpoint();
        if (raw.empty()) throw invalid_argument("empty load");
        int W=cm(truck.w),H=cm(truck.l);
        long long area=0;
        vector<Item> items;
        items.reserve(raw.size());
        for (auto a:raw) {
            Item r{cm(a.w),cm(a.l)};
            area+=1LL*r.w*r.h;
            items.push_back(r);
        }
        if (area>1LL*W*H) { ++n.queries; ++n.area; return false; }
        // Fig. 5 checks the incoming customer order and vehicle. The
        // incumbent writer separately indexes physical layouts by set,
        // since reordering a route never changes an unrestricted load.
        string key=to_string(v)+":";
        for (int id:order) key+=to_string(id)+",";
        if (successful.count(key)) { ++hits; return true; }
        stable_sort(items.begin(),items.end(),[](Item a,Item b){return a.w*a.h>b.w*b.h;});
        Layout out;
        bool ok;
        try {
            ok=attempt(true,items,W,H,out) || attempt(false,items,W,H,out);
        } catch (const eq::Deadline&) {
            ++n.interrupted;
            throw;
        }
        ++n.queries;
        if (!ok) { ++n.unknown; return false; }
        ++n.packed;
        eq::Layout witness;
        for (Box b:out) witness.push_back({b.x/100.,b.y/100.,b.w/100.,b.h/100.});
        eq::layouts.try_emplace(eq::key(order,v),std::move(witness));
        successful.insert(std::move(key));
        return true;
    }
};
} // namespace ils_loading
