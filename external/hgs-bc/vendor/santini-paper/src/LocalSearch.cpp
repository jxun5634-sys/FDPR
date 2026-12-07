#include "LocalSearch.h"

namespace genvrp {

    static std::vector<int> industrialVisits(Route const* r) {
        std::vector<int> out;
        std::set<int> seen;
        for(auto* node=r->depot->next;!node->isDepot;node=node->next) {
            if(!seen.insert(node->cour).second) throw std::runtime_error("Santini cyclic linked route");
            out.push_back(node->cour);
        }
        return out;
    }
    bool LocalSearch::industrialTryMove(bool (LocalSearch::*move)()) {
        auto* a=routeU;auto* b=routeV;
        auto before=industrialVisits(a);if(a!=b){auto other=industrialVisits(b);before.insert(before.end(),other.begin(),other.end());}
        std::sort(before.begin(),before.end());
        auto context=[&]() {
            std::ostringstream out;out<<" routes="<<a->cour<<','<<b->cour<<" original affected clients=";
            for(int c:before)out<<c<<',';return out.str();
        };
        Route savedA=*a,savedB=*b;
        std::vector<std::pair<Node*,Node>> saved;
        auto capture=[&](Route* r) {
            saved.push_back({r->depot,*r->depot});
            for(auto* node=r->depot->next;;node=node->next) {
                saved.push_back({node,*node});if(node->isDepot) break;
            }
        };
        capture(a);if(a!=b)capture(b);
        auto old=params.industrialRoute(industrialVisits(a),penaltyCapacityLS,a->industrialType).penalised(penaltyCapacityLS);
        if(a!=b)old+=params.industrialRoute(industrialVisits(b),penaltyCapacityLS,b->industrialType).penalised(penaltyCapacityLS);
        int savedMoves=nbMoves;bool savedCompleted=searchCompleted;
        industrialTesting=true;
        bool applied;
        try {applied=(this->*move)();}
        catch(std::exception const& e) {
            int id=move==&LocalSearch::move1?1:move==&LocalSearch::move2?2:move==&LocalSearch::move3?3:move==&LocalSearch::move4?4:move==&LocalSearch::move5?5:move==&LocalSearch::move6?6:move==&LocalSearch::move7?7:move==&LocalSearch::move8?8:9;
            throw std::runtime_error(std::string(e.what())+" move="+std::to_string(id)+" U="+std::to_string(nodeUIndex)+" V="+std::to_string(nodeVIndex)+context());
        }
        industrialTesting=false;
        if(!applied)return false; // Only the original structural guards ran.
        auto after=industrialVisits(a);if(a!=b){auto other=industrialVisits(b);after.insert(after.end(),other.begin(),other.end());}
        std::sort(after.begin(),after.end());
        if(before!=after) {
            int id=move==&LocalSearch::move1?1:move==&LocalSearch::move2?2:move==&LocalSearch::move3?3:move==&LocalSearch::move4?4:move==&LocalSearch::move5?5:move==&LocalSearch::move6?6:move==&LocalSearch::move7?7:move==&LocalSearch::move8?8:9;
            std::ostringstream detail;detail<<" U="<<nodeUIndex<<" V="<<nodeVIndex<<" after=";for(int c:after)detail<<c<<',';
            throw std::runtime_error("Santini move coverage changed id="+std::to_string(id)+context()+detail.str());
        }
        auto av=params.industrialRoute(industrialVisits(a),penaltyCapacityLS,-1);
        auto bv=params.industrialRoute(industrialVisits(b),penaltyCapacityLS,-1);
        double next=av.penalised(penaltyCapacityLS)+(a!=b?bv.penalised(penaltyCapacityLS):0);
        if(!std::isfinite(next) && params.industrialDiagnostics){auto& d=params.industrialDiagnostics->levels[params.industrialLevel];
            if(a->nbCustomers>4 || (a!=b && b->nbCustomers>4))++d.fourOrderRejects;else ++d.packingRejects;}
        if(std::isfinite(next) && next<old-MY_EPSILON) {
            a->industrialType=av.vehicle;updateRouteData(a);
            if(a!=b){b->industrialType=bv.vehicle;updateRouteData(b);}return true;
        }
        // Restore every touched node, depot, route cache and move stamp. Rejected
        // speculative states never enter the search or population.
        for(auto& [where,value]:saved)*where=value;
        *a=savedA;*b=savedB;nbMoves=savedMoves;searchCompleted=savedCompleted;
        if(savedA.nbCustomers==0)emptyRoutes.insert(a->cour);else emptyRoutes.erase(a->cour);
        if(savedB.nbCustomers==0)emptyRoutes.insert(b->cour);else emptyRoutes.erase(b->cour);
        return false;
    }
    bool LocalSearch::industrialSwapStar() {
        auto a=industrialVisits(routeU),b=industrialVisits(routeV);
        double old=params.industrialRoute(a,penaltyCapacityLS,routeU->industrialType).penalised(penaltyCapacityLS)
                  +params.industrialRoute(b,penaltyCapacityLS,routeV->industrialType).penalised(penaltyCapacityLS);
        double best=old;auto bestA=a,bestB=b;int typeA=routeU->industrialType,typeB=routeV->industrialType;
        auto test=[&](std::vector<int> const& x,std::vector<int> const& y) {
            auto u=params.industrialRoute(x,penaltyCapacityLS,-1),v=params.industrialRoute(y,penaltyCapacityLS,-1);
            double value=u.penalised(penaltyCapacityLS)+v.penalised(penaltyCapacityLS);
            if(!std::isfinite(value) && params.industrialDiagnostics){auto& d=params.industrialDiagnostics->levels[params.industrialLevel];
                if(x.size()>4 || y.size()>4)++d.fourOrderRejects;else ++d.packingRejects;}
            if(std::isfinite(value)&&value<best) {best=value;bestA=x;bestB=y;typeA=u.vehicle;typeB=v.vehicle;}
        };
        for(size_t i=0;i<a.size();++i)for(size_t j=0;j<b.size();++j) {
            auto x=a,y=b;x.erase(x.begin()+i);y.erase(y.begin()+j);
            for(size_t p=0;p<=x.size();++p)for(size_t q=0;q<=y.size();++q) {
                auto xx=x,yy=y;xx.insert(xx.begin()+p,b[j]);yy.insert(yy.begin()+q,a[i]);test(xx,yy);
            }
        }
        // The Santini archive includes both relocate directions in Swap*.
        for(size_t i=0;i<a.size();++i)for(size_t p=0;p<=b.size();++p) {
            auto x=a,y=b;x.erase(x.begin()+i);y.insert(y.begin()+p,a[i]);test(x,y);
        }
        for(size_t j=0;j<b.size();++j)for(size_t p=0;p<=a.size();++p) {
            auto x=a,y=b;y.erase(y.begin()+j);x.insert(x.begin()+p,b[j]);test(x,y);
        }
        if(best>old-MY_EPSILON)return false;
        auto rebuild=[&](Route* r,std::vector<int> const& visits,int type) {
            auto* end=&depotsEnd[r->cour];auto* previous=r->depot;
            for(int c:visits) {auto* node=&clients[c];previous->next=node;node->prev=previous;node->route=r;previous=node;}
            previous->next=end;end->prev=previous;end->next=r->depot;r->depot->prev=end;r->industrialType=type;
        };
        rebuild(routeU,bestA,typeA);rebuild(routeV,bestB,typeB);
        ++nbMoves;searchCompleted=false;updateRouteData(routeU);updateRouteData(routeV);return true;
    }

    bool LocalSearch::industrialReselectTypes() {
        if(!params.industrialRoute || !params.industrialReselect)return false;
        bool changed=false;
        for(auto& route:routes) {
            if(!route.nbCustomers)continue;
            auto visits=industrialVisits(&route);
            auto old=params.industrialRoute(visits,penaltyCapacityLS,route.industrialType);
            auto best=params.industrialRoute(visits,penaltyCapacityLS,-1);
            if(std::isfinite(best.penalised(penaltyCapacityLS)) &&
               best.penalised(penaltyCapacityLS)<old.penalised(penaltyCapacityLS)-MY_EPSILON) {
                route.industrialType=best.vehicle;++nbMoves;searchCompleted=false;
                updateRouteData(&route);changed=true;
                if(params.industrialDiagnostics){auto& d=params.industrialDiagnostics->levels[params.industrialLevel];
                    ++d.typeChanges;if(old.excess>MY_EPSILON && best.excess<=MY_EPSILON)++d.typeRepairs;}
            }
        }
        return changed;
    }

    void LocalSearch::run(Individual* indiv, double penaltyCapacityLS, double penaltyDurationLS) {
        this->penaltyCapacityLS = penaltyCapacityLS;
        this->penaltyDurationLS = penaltyDurationLS;
        loadIndividual(indiv);
        const bool repair=params.industrialRoute && penaltyCapacityLS>params.ga.penaltyCapacity*1.01;
        const bool wasInfeasible=!indiv->isFeasible;
        if(params.industrialDiagnostics) {
            auto& d=params.industrialDiagnostics->levels[params.industrialLevel];++d.lsCalls;
            if(repair && wasInfeasible)++d.repairCalls;
            for(auto const& r:routes)if(r.nbCustomers && r.industrialExcess>MY_EPSILON) {
                ++d.overweightRoutes;
                auto ids=industrialVisits(&r);
                for(int t=0;t<params.industrialVehicleCount;++t){auto v=params.industrialRoute(ids,penaltyCapacityLS,t);
                    if(std::isfinite(v.base)&&v.excess<=MY_EPSILON){++d.typeRepairableRoutes;break;}}
            }
        }
        // Fixed-order type changes must also run when a repair changes only
        // the penalty. Weight remains soft, including in the boosted pass.
        industrialReselectTypes();

        // Shuffling O(n) elements at each call of the local search: sufficient to randomize while not generating a bottleneck
        random_shuffle(orderNodes.begin(), orderNodes.end());
        random_shuffle(orderRoutes.begin(), orderRoutes.end());
        for(int i = 1; i <= params.data.nbClients; i++)
            if(std::rand() % params.ga.nbGranular == 0)
                random_shuffle(params.data.correlatedVertices[i].begin(), params.data.correlatedVertices[i].end());

        searchCompleted = false;
        for(loopID = 0; !searchCompleted; loopID++) {
            searchCompleted = true;

            /* CLASSICAL ROUTE IMPROVEMENT (RI) MOVES SUBJECT TO A PROXIMITY RESTRICTION */
            for(int posU = 0; posU < params.data.nbClients; posU++) {
                nodeU = &clients[orderNodes[posU]];
                int lastTestRINodeU = nodeU->whenLastTestedRI;
                nodeU->whenLastTestedRI = nbMoves;
                for(int posV = 0; posV < (int)params.data.correlatedVertices[nodeU->cour].size(); posV++) {
                    nodeV = &clients[params.data.correlatedVertices[nodeU->cour][posV]];
                    if(loopID == 0 || std::max<int>(nodeU->route->whenLastModified, nodeV->route->whenLastModified) >
                                          lastTestRINodeU) // only evaluate moves involving routes that have been modified since last move evaluations for nodeU
                    {
                        // Randomizing the order of the neighborhoods within this loop does not matter much as we are already randomizing the order of the node
                        // pairs (and it's not very common to find improving moves of different types for the same node pair)
                        setLocalVariablesRouteU();
                        setLocalVariablesRouteV();
                        if(move1())
                            continue; // RELOCATE
                        if(move2())
                            continue; // RELOCATE
                        if(move3())
                            continue; // RELOCATE
                        if(nodeUIndex <= nodeVIndex && move4())
                            continue; // SWAP
                        if(move5())
                            continue; // SWAP
                        if(nodeUIndex <= nodeVIndex && move6())
                            continue; // SWAP
                        if(routeU == routeV && move7())
                            continue; // 2-OPT
                        if(routeU != routeV && move8())
                            continue; // 2-OPT*
                        if(routeU != routeV && move9())
                            continue; // 2-OPT*

                        // Trying moves that insert nodeU directly after the depot
                        if(nodeV->prev->isDepot) {
                            nodeV = nodeV->prev;
                            setLocalVariablesRouteV();
                            if(move1())
                                continue; // RELOCATE
                            if(move2())
                                continue; // RELOCATE
                            if(move3())
                                continue; // RELOCATE
                            if(routeU != routeV && move8())
                                continue; // 2-OPT*
                            if(routeU != routeV && move9())
                                continue; // 2-OPT*
                        }
                    }
                }

                /* MOVES INVOLVING AN EMPTY ROUTE -- NOT TESTED IN THE FIRST LOOP TO AVOID INCREASING TOO MUCH THE FLEET SIZE */
                if(loopID > 0 && !emptyRoutes.empty()) {
                    nodeV = routes[*emptyRoutes.begin()].depot;
                    setLocalVariablesRouteU();
                    setLocalVariablesRouteV();
                    if(move1())
                        continue; // RELOCATE
                    if(move2())
                        continue; // RELOCATE
                    if(move3())
                        continue; // RELOCATE
                    if(move9())
                        continue; // 2-OPT*
                }
            }

            /* (SWAP*) MOVES LIMITED TO ROUTE PAIRS WHOSE CIRCLE SECTORS OVERLAP */
            for(int rU = 0; rU < params.data.nbVehicles; rU++) {
                routeU = &routes[orderRoutes[rU]];
                int lastTestSWAPStarRouteU = routeU->whenLastTestedSWAPStar;
                routeU->whenLastTestedSWAPStar = nbMoves;
                for(int rV = 0; rV < params.data.nbVehicles; rV++) {
                    routeV = &routes[orderRoutes[rV]];
                    if(routeU->nbCustomers > 0 && routeV->nbCustomers > 0 && routeU->cour < routeV->cour &&
                       (loopID == 0 || std::max<int>(routeU->whenLastModified, routeV->whenLastModified) > lastTestSWAPStarRouteU))
                        if(CircleSector::overlap(routeU->sector, routeV->sector))
                            swapStar();
                }
            }
        }

        // Register the solution produced by the LS in the individual
        exportIndividual(indiv);
        if(params.industrialDiagnostics){auto& d=params.industrialDiagnostics->levels[params.industrialLevel];
            if(indiv->isFeasible){++d.feasibleAfter;if(repair && wasInfeasible)++d.repairSuccess;}}
    }

    void LocalSearch::setLocalVariablesRouteU() {
        routeU = nodeU->route;
        nodeX = nodeU->next;
        nodeXNextIndex = nodeX->next->cour;
        nodeUIndex = nodeU->cour;
        nodeUPrevIndex = nodeU->prev->cour;
        nodeXIndex = nodeX->cour;
        loadU = params.data.cli[nodeUIndex].demand;
        serviceU = params.data.cli[nodeUIndex].serviceDuration;
        loadX = params.data.cli[nodeXIndex].demand;
        serviceX = params.data.cli[nodeXIndex].serviceDuration;
    }

    void LocalSearch::setLocalVariablesRouteV() {
        routeV = nodeV->route;
        nodeY = nodeV->next;
        nodeYNextIndex = nodeY->next->cour;
        nodeVIndex = nodeV->cour;
        nodeVPrevIndex = nodeV->prev->cour;
        nodeYIndex = nodeY->cour;
        loadV = params.data.cli[nodeVIndex].demand;
        serviceV = params.data.cli[nodeVIndex].serviceDuration;
        loadY = params.data.cli[nodeYIndex].demand;
        serviceY = params.data.cli[nodeYIndex].serviceDuration;
    }

    bool LocalSearch::move1() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move1);
        double costSuppU =
            params.data.timeCost[nodeUPrevIndex][nodeXIndex] - params.data.timeCost[nodeUPrevIndex][nodeUIndex] - params.data.timeCost[nodeUIndex][nodeXIndex];
        double costSuppV =
            params.data.timeCost[nodeVIndex][nodeUIndex] + params.data.timeCost[nodeUIndex][nodeYIndex] - params.data.timeCost[nodeVIndex][nodeYIndex];

        if(routeU != routeV) {
            costSuppU += penaltyExcessDuration(routeU->duration + costSuppU - serviceU) + penaltyExcessLoad(routeU->load - loadU) - routeU->penalty;

            costSuppV += penaltyExcessDuration(routeV->duration + costSuppV + serviceU) + penaltyExcessLoad(routeV->load + loadU) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeUIndex == nodeYIndex)
            return false;

        insertNode(nodeU, nodeV);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move2() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move2);
        double costSuppU = params.data.timeCost[nodeUPrevIndex][nodeXNextIndex] - params.data.timeCost[nodeUPrevIndex][nodeUIndex] -
                           params.data.timeCost[nodeXIndex][nodeXNextIndex];
        double costSuppV =
            params.data.timeCost[nodeVIndex][nodeUIndex] + params.data.timeCost[nodeXIndex][nodeYIndex] - params.data.timeCost[nodeVIndex][nodeYIndex];

        if(routeU != routeV) {
            costSuppU += penaltyExcessDuration(routeU->duration + costSuppU - params.data.timeCost[nodeUIndex][nodeXIndex] - serviceU - serviceX) +
                         penaltyExcessLoad(routeU->load - loadU - loadX) - routeU->penalty;

            costSuppV += penaltyExcessDuration(routeV->duration + costSuppV + params.data.timeCost[nodeUIndex][nodeXIndex] + serviceU + serviceX) +
                         penaltyExcessLoad(routeV->load + loadU + loadX) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeU == nodeY || nodeV == nodeX || nodeX->isDepot)
            return false;

        insertNode(nodeU, nodeV);
        insertNode(nodeX, nodeU);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move3() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move3);
        double costSuppU = params.data.timeCost[nodeUPrevIndex][nodeXNextIndex] - params.data.timeCost[nodeUPrevIndex][nodeUIndex] -
                           params.data.timeCost[nodeUIndex][nodeXIndex] - params.data.timeCost[nodeXIndex][nodeXNextIndex];
        double costSuppV = params.data.timeCost[nodeVIndex][nodeXIndex] + params.data.timeCost[nodeXIndex][nodeUIndex] +
                           params.data.timeCost[nodeUIndex][nodeYIndex] - params.data.timeCost[nodeVIndex][nodeYIndex];

        if(routeU != routeV) {
            costSuppU +=
                penaltyExcessDuration(routeU->duration + costSuppU - serviceU - serviceX) + penaltyExcessLoad(routeU->load - loadU - loadX) - routeU->penalty;

            costSuppV +=
                penaltyExcessDuration(routeV->duration + costSuppV + serviceU + serviceX) + penaltyExcessLoad(routeV->load + loadU + loadX) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeU == nodeY || nodeX == nodeV || nodeX->isDepot)
            return false;

        insertNode(nodeX, nodeV);
        insertNode(nodeU, nodeX);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move4() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move4);
        double costSuppU = params.data.timeCost[nodeUPrevIndex][nodeVIndex] + params.data.timeCost[nodeVIndex][nodeXIndex] -
                           params.data.timeCost[nodeUPrevIndex][nodeUIndex] - params.data.timeCost[nodeUIndex][nodeXIndex];
        double costSuppV = params.data.timeCost[nodeVPrevIndex][nodeUIndex] + params.data.timeCost[nodeUIndex][nodeYIndex] -
                           params.data.timeCost[nodeVPrevIndex][nodeVIndex] - params.data.timeCost[nodeVIndex][nodeYIndex];

        if(routeU != routeV) {
            costSuppU +=
                penaltyExcessDuration(routeU->duration + costSuppU + serviceV - serviceU) + penaltyExcessLoad(routeU->load + loadV - loadU) - routeU->penalty;

            costSuppV +=
                penaltyExcessDuration(routeV->duration + costSuppV - serviceV + serviceU) + penaltyExcessLoad(routeV->load + loadU - loadV) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeUIndex == nodeVPrevIndex || nodeUIndex == nodeYIndex)
            return false;

        swapNode(nodeU, nodeV);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move5() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move5);
        double costSuppU = params.data.timeCost[nodeUPrevIndex][nodeVIndex] + params.data.timeCost[nodeVIndex][nodeXNextIndex] -
                           params.data.timeCost[nodeUPrevIndex][nodeUIndex] - params.data.timeCost[nodeXIndex][nodeXNextIndex];
        double costSuppV = params.data.timeCost[nodeVPrevIndex][nodeUIndex] + params.data.timeCost[nodeXIndex][nodeYIndex] -
                           params.data.timeCost[nodeVPrevIndex][nodeVIndex] - params.data.timeCost[nodeVIndex][nodeYIndex];

        if(routeU != routeV) {
            costSuppU += penaltyExcessDuration(routeU->duration + costSuppU - params.data.timeCost[nodeUIndex][nodeXIndex] + serviceV - serviceU - serviceX) +
                         penaltyExcessLoad(routeU->load + loadV - loadU - loadX) - routeU->penalty;

            costSuppV += penaltyExcessDuration(routeV->duration + costSuppV + params.data.timeCost[nodeUIndex][nodeXIndex] - serviceV + serviceU + serviceX) +
                         penaltyExcessLoad(routeV->load + loadU + loadX - loadV) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeU == nodeV->prev || nodeX == nodeV->prev || nodeU == nodeY || nodeX->isDepot)
            return false;

        swapNode(nodeU, nodeV);
        insertNode(nodeX, nodeU);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move6() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move6);
        double costSuppU = params.data.timeCost[nodeUPrevIndex][nodeVIndex] + params.data.timeCost[nodeYIndex][nodeXNextIndex] -
                           params.data.timeCost[nodeUPrevIndex][nodeUIndex] - params.data.timeCost[nodeXIndex][nodeXNextIndex];
        double costSuppV = params.data.timeCost[nodeVPrevIndex][nodeUIndex] + params.data.timeCost[nodeXIndex][nodeYNextIndex] -
                           params.data.timeCost[nodeVPrevIndex][nodeVIndex] - params.data.timeCost[nodeYIndex][nodeYNextIndex];

        if(routeU != routeV) {
            costSuppU += penaltyExcessDuration(routeU->duration + costSuppU - params.data.timeCost[nodeUIndex][nodeXIndex] +
                                               params.data.timeCost[nodeVIndex][nodeYIndex] + serviceV + serviceY - serviceU - serviceX) +
                         penaltyExcessLoad(routeU->load + loadV + loadY - loadU - loadX) - routeU->penalty;

            costSuppV += penaltyExcessDuration(routeV->duration + costSuppV + params.data.timeCost[nodeUIndex][nodeXIndex] -
                                               params.data.timeCost[nodeVIndex][nodeYIndex] - serviceV - serviceY + serviceU + serviceX) +
                         penaltyExcessLoad(routeV->load + loadU + loadX - loadV - loadY) - routeV->penalty;
        }

        if(!industrialTesting && costSuppU + costSuppV > -MY_EPSILON)
            return false;
        if(nodeX->isDepot || nodeY->isDepot || nodeY == nodeU->prev || nodeU == nodeY || nodeX == nodeV || nodeV == nodeX->next)
            return false;

        swapNode(nodeU, nodeV);
        swapNode(nodeX, nodeY);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        if(routeU != routeV)
            updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move7() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move7);
        if(nodeU->position > nodeV->position)
            return false;

        double cost = params.data.timeCost[nodeUIndex][nodeVIndex] + params.data.timeCost[nodeXIndex][nodeYIndex] -
                      params.data.timeCost[nodeUIndex][nodeXIndex] - params.data.timeCost[nodeVIndex][nodeYIndex] + nodeV->cumulatedReversalDistance -
                      nodeX->cumulatedReversalDistance;

        if(!industrialTesting && cost > -MY_EPSILON)
            return false;
        if(nodeU->next == nodeV)
            return false;

        Node* nodeNum = nodeX->next;
        nodeX->prev = nodeNum;
        nodeX->next = nodeY;

        while(nodeNum != nodeV) {
            Node* temp = nodeNum->next;
            nodeNum->next = nodeNum->prev;
            nodeNum->prev = temp;
            nodeNum = temp;
        }

        nodeV->next = nodeV->prev;
        nodeV->prev = nodeU;
        nodeU->next = nodeV;
        nodeY->prev = nodeX;

        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        return true;
    }

    bool LocalSearch::move8() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move8);
        // Empty U suffix plus empty V prefix is the other 2-opt* no-op,
        // excluded implicitly by the original zero-delta numeric gate.
        if(industrialTesting && nodeX->isDepot && nodeV->isDepot) return false;
        double cost = params.data.timeCost[nodeUIndex][nodeVIndex] + params.data.timeCost[nodeXIndex][nodeYIndex] -
                      params.data.timeCost[nodeUIndex][nodeXIndex] - params.data.timeCost[nodeVIndex][nodeYIndex] +
                      penaltyExcessDuration(nodeU->cumulatedTime + nodeV->cumulatedTime + nodeV->cumulatedReversalDistance +
                                            params.data.timeCost[nodeUIndex][nodeVIndex]) +
                      penaltyExcessDuration(routeU->duration - nodeU->cumulatedTime - params.data.timeCost[nodeUIndex][nodeXIndex] + routeU->reversalDistance -
                                            nodeX->cumulatedReversalDistance + routeV->duration - nodeV->cumulatedTime -
                                            params.data.timeCost[nodeVIndex][nodeYIndex] + params.data.timeCost[nodeXIndex][nodeYIndex]) +
                      penaltyExcessLoad(nodeU->cumulatedLoad + nodeV->cumulatedLoad) +
                      penaltyExcessLoad(routeU->load + routeV->load - nodeU->cumulatedLoad - nodeV->cumulatedLoad) - routeU->penalty - routeV->penalty +
                      nodeV->cumulatedReversalDistance + routeU->reversalDistance - nodeX->cumulatedReversalDistance;

        if(!industrialTesting && cost > -MY_EPSILON)
            return false;

        Node* depotU = routeU->depot;
        Node* depotV = routeV->depot;
        Node* depotUFin = routeU->depot->prev;
        Node* depotVFin = routeV->depot->prev;
        Node* depotVSuiv = depotV->next;

        Node* temp;
        Node* xx = nodeX;
        Node* vv = nodeV;

        while(!xx->isDepot) {
            temp = xx->next;
            xx->next = xx->prev;
            xx->prev = temp;
            xx->route = routeV;
            xx = temp;
        }

        while(!vv->isDepot) {
            temp = vv->prev;
            vv->prev = vv->next;
            vv->next = temp;
            vv->route = routeU;
            vv = temp;
        }

        nodeU->next = nodeV;
        nodeV->prev = nodeU;
        nodeX->next = nodeY;
        nodeY->prev = nodeX;

        if(nodeX->isDepot) {
            depotUFin->next = depotU;
            depotUFin->prev = depotVSuiv;
            depotUFin->prev->next = depotUFin;
            depotV->next = nodeY;
            nodeY->prev = depotV;
        } else if(nodeV->isDepot) {
            depotV->next = depotUFin->prev;
            depotV->next->prev = depotV;
            depotV->prev = depotVFin;
            depotUFin->prev = nodeU;
            nodeU->next = depotUFin;
        } else {
            depotV->next = depotUFin->prev;
            depotV->next->prev = depotV;
            depotUFin->prev = depotVSuiv;
            depotUFin->prev->next = depotUFin;
        }

        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::move9() {
        if(params.industrialRoute && !industrialTesting) return industrialTryMove(&LocalSearch::move9);
        // Exchanging two empty tails is a no-op. The original cost gate rejects
        // it before its linked-list apply, whose empty-tail case assumes one
        // tail is nonempty. Preserve that exclusion in exact target evaluation.
        if(industrialTesting && nodeX->isDepot && nodeY->isDepot) return false;
        double cost = params.data.timeCost[nodeUIndex][nodeYIndex] + params.data.timeCost[nodeVIndex][nodeXIndex] -
                      params.data.timeCost[nodeUIndex][nodeXIndex] - params.data.timeCost[nodeVIndex][nodeYIndex] +
                      penaltyExcessDuration(nodeU->cumulatedTime + routeV->duration - nodeV->cumulatedTime - params.data.timeCost[nodeVIndex][nodeYIndex] +
                                            params.data.timeCost[nodeUIndex][nodeYIndex]) +
                      penaltyExcessDuration(routeU->duration - nodeU->cumulatedTime - params.data.timeCost[nodeUIndex][nodeXIndex] + nodeV->cumulatedTime +
                                            params.data.timeCost[nodeVIndex][nodeXIndex]) +
                      penaltyExcessLoad(nodeU->cumulatedLoad + routeV->load - nodeV->cumulatedLoad) +
                      penaltyExcessLoad(nodeV->cumulatedLoad + routeU->load - nodeU->cumulatedLoad) - routeU->penalty - routeV->penalty;

        if(!industrialTesting && cost > -MY_EPSILON)
            return false;

        Node* depotU = routeU->depot;
        Node* depotV = routeV->depot;
        Node* depotUFin = depotU->prev;
        Node* depotVFin = depotV->prev;
        Node* depotUpred = depotUFin->prev;

        Node* count = nodeY;
        while(!count->isDepot) {
            count->route = routeU;
            count = count->next;
        }

        count = nodeX;
        while(!count->isDepot) {
            count->route = routeV;
            count = count->next;
        }

        nodeU->next = nodeY;
        nodeY->prev = nodeU;
        nodeV->next = nodeX;
        nodeX->prev = nodeV;

        if(nodeX->isDepot) {
            depotUFin->prev = depotVFin->prev;
            depotUFin->prev->next = depotUFin;
            nodeV->next = depotVFin;
            depotVFin->prev = nodeV;
        } else {
            depotUFin->prev = depotVFin->prev;
            depotUFin->prev->next = depotUFin;
            depotVFin->prev = depotUpred;
            depotVFin->prev->next = depotVFin;
        }

        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        updateRouteData(routeV);
        return true;
    }

    bool LocalSearch::swapStar() {
        if(params.industrialRoute) return industrialSwapStar();
        SwapStarElement myBestSwapStar;

        // Preprocessing insertion costs
        preprocessInsertions(routeU, routeV);
        preprocessInsertions(routeV, routeU);

        // Evaluating the moves
        for(nodeU = routeU->depot->next; !nodeU->isDepot; nodeU = nodeU->next) {
            for(nodeV = routeV->depot->next; !nodeV->isDepot; nodeV = nodeV->next) {
                double deltaPenRouteU =
                    penaltyExcessLoad(routeU->load + params.data.cli[nodeV->cour].demand - params.data.cli[nodeU->cour].demand) - routeU->penalty;
                double deltaPenRouteV =
                    penaltyExcessLoad(routeV->load + params.data.cli[nodeU->cour].demand - params.data.cli[nodeV->cour].demand) - routeV->penalty;

                // Quick filter: possibly early elimination of many SWAP* due to the capacity constraints/penalties and bounds on insertion costs
                if(deltaPenRouteU + nodeU->deltaRemoval + deltaPenRouteV + nodeV->deltaRemoval <= 0) {
                    SwapStarElement mySwapStar;
                    mySwapStar.U = nodeU;
                    mySwapStar.V = nodeV;

                    // Evaluate best reinsertion cost of U in the route of V where V has been removed
                    double extraV = getCheapestInsertSimultRemoval(nodeU, nodeV, mySwapStar.bestPositionU);

                    // Evaluate best reinsertion cost of V in the route of U where U has been removed
                    double extraU = getCheapestInsertSimultRemoval(nodeV, nodeU, mySwapStar.bestPositionV);

                    // Evaluating final cost
                    mySwapStar.moveCost = deltaPenRouteU + nodeU->deltaRemoval + extraU + deltaPenRouteV + nodeV->deltaRemoval + extraV +
                                          penaltyExcessDuration(routeU->duration + nodeU->deltaRemoval + extraU + params.data.cli[nodeV->cour].serviceDuration -
                                                                params.data.cli[nodeU->cour].serviceDuration) +
                                          penaltyExcessDuration(routeV->duration + nodeV->deltaRemoval + extraV - params.data.cli[nodeV->cour].serviceDuration +
                                                                params.data.cli[nodeU->cour].serviceDuration);

                    if(mySwapStar.moveCost < myBestSwapStar.moveCost)
                        myBestSwapStar = mySwapStar;
                }
            }
        }

        // Including RELOCATE from nodeU towards routeV (costs nothing to include in the evaluation at this step since we already have the best insertion
        // location) Moreover, since the granularity criterion is different, this can lead to different improving moves
        for(nodeU = routeU->depot->next; !nodeU->isDepot; nodeU = nodeU->next) {
            SwapStarElement mySwapStar;
            mySwapStar.U = nodeU;
            mySwapStar.bestPositionU = bestInsertClient[routeV->cour][nodeU->cour].bestLocation[0];
            double deltaDistRouteU = params.data.timeCost[nodeU->prev->cour][nodeU->next->cour] - params.data.timeCost[nodeU->prev->cour][nodeU->cour] -
                                     params.data.timeCost[nodeU->cour][nodeU->next->cour];
            double deltaDistRouteV = bestInsertClient[routeV->cour][nodeU->cour].bestCost[0];
            mySwapStar.moveCost = deltaDistRouteU + deltaDistRouteV + penaltyExcessLoad(routeU->load - params.data.cli[nodeU->cour].demand) - routeU->penalty +
                                  penaltyExcessLoad(routeV->load + params.data.cli[nodeU->cour].demand) - routeV->penalty +
                                  penaltyExcessDuration(routeU->duration + deltaDistRouteU - params.data.cli[nodeU->cour].serviceDuration) +
                                  penaltyExcessDuration(routeV->duration + deltaDistRouteV + params.data.cli[nodeU->cour].serviceDuration);

            if(mySwapStar.moveCost < myBestSwapStar.moveCost)
                myBestSwapStar = mySwapStar;
        }

        // Including RELOCATE from nodeV towards routeU
        for(nodeV = routeV->depot->next; !nodeV->isDepot; nodeV = nodeV->next) {
            SwapStarElement mySwapStar;
            mySwapStar.V = nodeV;
            mySwapStar.bestPositionV = bestInsertClient[routeU->cour][nodeV->cour].bestLocation[0];
            double deltaDistRouteU = bestInsertClient[routeU->cour][nodeV->cour].bestCost[0];
            double deltaDistRouteV = params.data.timeCost[nodeV->prev->cour][nodeV->next->cour] - params.data.timeCost[nodeV->prev->cour][nodeV->cour] -
                                     params.data.timeCost[nodeV->cour][nodeV->next->cour];
            mySwapStar.moveCost = deltaDistRouteU + deltaDistRouteV + penaltyExcessLoad(routeU->load + params.data.cli[nodeV->cour].demand) - routeU->penalty +
                                  penaltyExcessLoad(routeV->load - params.data.cli[nodeV->cour].demand) - routeV->penalty +
                                  penaltyExcessDuration(routeU->duration + deltaDistRouteU + params.data.cli[nodeV->cour].serviceDuration) +
                                  penaltyExcessDuration(routeV->duration + deltaDistRouteV - params.data.cli[nodeV->cour].serviceDuration);

            if(mySwapStar.moveCost < myBestSwapStar.moveCost)
                myBestSwapStar = mySwapStar;
        }

        if(myBestSwapStar.moveCost > -MY_EPSILON)
            return false;

        // Applying the best move in case of improvement
        if(myBestSwapStar.bestPositionU != NULL)
            insertNode(myBestSwapStar.U, myBestSwapStar.bestPositionU);
        if(myBestSwapStar.bestPositionV != NULL)
            insertNode(myBestSwapStar.V, myBestSwapStar.bestPositionV);
        nbMoves++; // Increment move counter before updating route data
        searchCompleted = false;
        updateRouteData(routeU);
        updateRouteData(routeV);
        return true;
    }

    double LocalSearch::getCheapestInsertSimultRemoval(Node* U, Node* V, Node*& bestPosition) {
        ThreeBestInsert* myBestInsert = &bestInsertClient[V->route->cour][U->cour];
        bool found = false;

        // Find best insertion in the route such that V is not next or pred (can only belong to the top three locations)
        bestPosition = myBestInsert->bestLocation[0];
        double bestCost = myBestInsert->bestCost[0];
        found = (bestPosition != V && bestPosition->next != V);
        if(!found && myBestInsert->bestLocation[1] != NULL) {
            bestPosition = myBestInsert->bestLocation[1];
            bestCost = myBestInsert->bestCost[1];
            found = (bestPosition != V && bestPosition->next != V);
            if(!found && myBestInsert->bestLocation[2] != NULL) {
                bestPosition = myBestInsert->bestLocation[2];
                bestCost = myBestInsert->bestCost[2];
                found = true;
            }
        }

        // Compute insertion in the place of V
        double deltaCost =
            params.data.timeCost[V->prev->cour][U->cour] + params.data.timeCost[U->cour][V->next->cour] - params.data.timeCost[V->prev->cour][V->next->cour];
        if(!found || deltaCost < bestCost) {
            bestPosition = V->prev;
            bestCost = deltaCost;
        }

        return bestCost;
    }

    void LocalSearch::preprocessInsertions(Route* R1, Route* R2) {
        for(Node* U = R1->depot->next; !U->isDepot; U = U->next) {
            // Performs the preprocessing
            U->deltaRemoval = params.data.timeCost[U->prev->cour][U->next->cour] - params.data.timeCost[U->prev->cour][U->cour] -
                              params.data.timeCost[U->cour][U->next->cour];
            if(R2->whenLastModified > bestInsertClient[R2->cour][U->cour].whenLastCalculated) {
                bestInsertClient[R2->cour][U->cour].reset();
                bestInsertClient[R2->cour][U->cour].whenLastCalculated = nbMoves;
                bestInsertClient[R2->cour][U->cour].bestCost[0] =
                    params.data.timeCost[0][U->cour] + params.data.timeCost[U->cour][R2->depot->next->cour] - params.data.timeCost[0][R2->depot->next->cour];
                bestInsertClient[R2->cour][U->cour].bestLocation[0] = R2->depot;
                for(Node* V = R2->depot->next; !V->isDepot; V = V->next) {
                    double deltaCost =
                        params.data.timeCost[V->cour][U->cour] + params.data.timeCost[U->cour][V->next->cour] - params.data.timeCost[V->cour][V->next->cour];
                    bestInsertClient[R2->cour][U->cour].compareAndAdd(deltaCost, V);
                }
            }
        }
    }

    void LocalSearch::insertNode(Node* U, Node* V) {
        U->prev->next = U->next;
        U->next->prev = U->prev;
        V->next->prev = U;
        U->prev = V;
        U->next = V->next;
        V->next = U;
        U->route = V->route;
    }

    void LocalSearch::swapNode(Node* U, Node* V) {
        Node* myVPred = V->prev;
        Node* myVSuiv = V->next;
        Node* myUPred = U->prev;
        Node* myUSuiv = U->next;
        Route* myRouteU = U->route;
        Route* myRouteV = V->route;

        myUPred->next = V;
        myUSuiv->prev = V;
        myVPred->next = U;
        myVSuiv->prev = U;

        U->prev = myVPred;
        U->next = myVSuiv;
        V->prev = myUPred;
        V->next = myUSuiv;

        U->route = myRouteV;
        V->route = myRouteU;
    }

    void LocalSearch::updateRouteData(Route* myRoute) {
        int myplace = 0;
        double myload = 0.;
        double mytime = 0.;
        double myReversalDistance = 0.;
        double myXvalue = 0.;
        double myYvalue = 0.;

        Node* mynode = myRoute->depot;
        mynode->position = 0;
        mynode->cumulatedLoad = 0.;
        mynode->cumulatedTime = 0.;
        mynode->cumulatedReversalDistance = 0.;

        bool firstIt = true;
        while(!mynode->isDepot || firstIt) {
            mynode = mynode->next;
            myplace++;
            if(params.industrialRoute && myplace>params.data.nbClients+1) throw std::runtime_error("Santini route update cycle");
            mynode->position = myplace;
            myload += params.data.cli[mynode->cour].demand;
            mytime += params.data.timeCost[mynode->prev->cour][mynode->cour] + params.data.cli[mynode->cour].serviceDuration;
            myReversalDistance += params.data.timeCost[mynode->cour][mynode->prev->cour] - params.data.timeCost[mynode->prev->cour][mynode->cour];
            myXvalue += params.data.cli[mynode->cour].coordX;
            myYvalue += params.data.cli[mynode->cour].coordY;
            mynode->cumulatedLoad = myload;
            mynode->cumulatedTime = mytime;
            mynode->cumulatedReversalDistance = myReversalDistance;
            if(!mynode->isDepot) {
                if(firstIt)
                    myRoute->sector.initialize(params.data.cli[mynode->cour].polarAngle);
                else
                    myRoute->sector.extend(params.data.cli[mynode->cour].polarAngle);
            }
            firstIt = false;
        }

        myRoute->duration = mytime;
        myRoute->load = myload;
        myRoute->penalty = penaltyExcessDuration(mytime) + penaltyExcessLoad(myload);
        myRoute->nbCustomers = myplace - 1;
        if(params.industrialRoute) {
            auto value=params.industrialRoute(industrialVisits(myRoute),penaltyCapacityLS,myRoute->industrialType);
            myRoute->industrialBase=value.base;myRoute->industrialExcess=value.excess;
            myRoute->penalty=penaltyCapacityLS*value.excess;
        }
        myRoute->reversalDistance = myReversalDistance;
        // Remember "when" this route has been last modified (will be used to filter unnecessary move evaluations)
        myRoute->whenLastModified = nbMoves;

        const auto depotX = params.data.cli[0].coordX;
        const auto depotY = params.data.cli[0].coordY;

        if(myRoute->nbCustomers == 0) {
            myRoute->polarAngleBarycenter = 1.e30;
            emptyRoutes.insert(myRoute->cour);
        } else {
            myRoute->polarAngleBarycenter = atan2(myYvalue / (double)myplace - depotY, myXvalue / (double)myplace - depotX);
            emptyRoutes.erase(myRoute->cour);
        }

        myRoute->baryX = myXvalue / (double)myplace - depotX;
        myRoute->baryY = myYvalue / (double)myplace - depotY;
    }

    void LocalSearch::loadIndividual(Individual* indiv) {
        emptyRoutes.clear();
        nbMoves = 0;
        for(int r = 0; r < params.data.nbVehicles; r++) {
            Node* myDepot = &depots[r];
            Node* myDepotFin = &depotsEnd[r];
            Route* myRoute = &routes[r];
            if(params.industrialRoute) myRoute->industrialType=indiv->industrialTypes.at(r);
            myDepot->prev = myDepotFin;
            myDepotFin->next = myDepot;
            if(!indiv->routes[r].empty()) {
                Node* myClient = &clients[indiv->routes[r][0]];
                myClient->route = myRoute;
                myClient->prev = myDepot;
                myDepot->next = myClient;
                for(int i = 1; i < (int)indiv->routes[r].size(); i++) {
                    Node* myClientPred = myClient;
                    myClient = &clients[indiv->routes[r][i]];
                    myClient->prev = myClientPred;
                    myClientPred->next = myClient;
                    myClient->route = myRoute;
                }
                myClient->next = myDepotFin;
                myDepotFin->prev = myClient;
            } else {
                myDepot->next = myDepotFin;
                myDepotFin->prev = myDepot;
            }
            updateRouteData(&routes[r]);
            routes[r].whenLastTestedSWAPStar = -1;
            for(int i = 1; i <= params.data.nbClients; i++) // Initializing memory structures
                bestInsertClient[r][i].whenLastCalculated = -1;
        }

        for(int i = 1; i <= params.data.nbClients; i++) // Initializing memory structures
            clients[i].whenLastTestedRI = -1;
    }

    void LocalSearch::exportIndividual(Individual* indiv) {
        if(params.industrialRoute) indiv->industrialTypes.resize(params.data.nbVehicles,-1);
        std::vector<std::pair<double, int>> routePolarAngles;
        for(int r = 0; r < params.data.nbVehicles; r++)
            routePolarAngles.push_back(std::pair<double, int>(routes[r].polarAngleBarycenter, r));
        std::sort(routePolarAngles.begin(), routePolarAngles.end()); // empty routes have a polar angle of 1.e30, and therefore will always appear at the end

        int pos = 0;
        indiv->barycentres.clear();
        for(int r = 0; r < params.data.nbVehicles; r++) {
            indiv->routes[r].clear();
            if(params.industrialRoute) indiv->industrialTypes[r]=routes[routePolarAngles[r].second].industrialType;
            if(routes[r].polarAngleBarycenter < 1.e29) {
                indiv->barycentres.emplace_back(routes[r].baryX, routes[r].baryY, routes[r].polarAngleBarycenter);
            } else {
                indiv->barycentres.emplace_back(0., 0., 0.); // TV: reading your conventions, it seems that the barycenter should be 0 for empty routes
            }
            Node* node = depots[routePolarAngles[r].second].next;
            while(!node->isDepot) {
                indiv->giantTour[pos] = node->cour;
                indiv->routes[r].push_back(node->cour);
                node = node->next;
                pos++;
            }
        }

        indiv->evaluateCompleteCost();
    }

    LocalSearch::LocalSearch(Params& params) : params(params) {
        clients = std::vector<Node>(params.data.nbClients + 1);
        routes = std::vector<Route>(params.data.nbVehicles);
        depots = std::vector<Node>(params.data.nbVehicles);
        depotsEnd = std::vector<Node>(params.data.nbVehicles);
        bestInsertClient = std::vector<std::vector<ThreeBestInsert>>(params.data.nbVehicles, std::vector<ThreeBestInsert>(params.data.nbClients + 1));

        for(int i = 0; i <= params.data.nbClients; i++) {
            clients[i].cour = i;
            clients[i].isDepot = false;
        }
        for(int i = 0; i < params.data.nbVehicles; i++) {
            routes[i].cour = i;
            routes[i].depot = &depots[i];
            depots[i].cour = 0;
            depots[i].isDepot = true;
            depots[i].route = &routes[i];
            depotsEnd[i].cour = 0;
            depotsEnd[i].isDepot = true;
            depotsEnd[i].route = &routes[i];
        }
        for(int i = 1; i <= params.data.nbClients; i++)
            orderNodes.push_back(i);
        for(int r = 0; r < params.data.nbVehicles; r++)
            orderRoutes.push_back(r);
    }
} // namespace genvrp
