#include <autoware_lanelet2_extension/io/autoware_osm_parser.hpp>
#include <lanelet2_io/Io.h>
#include <lanelet2_projection/UTM.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <iostream>
#include <fstream>
int main(int argc,char** argv){
 if(argc!=3)return 2;
 lanelet::ErrorMessages errors;
 lanelet::projection::SphericalMercatorProjector projector(lanelet::Origin({0.0,0.0}));
 auto map=lanelet::load(argv[1],"autoware_osm_handler",projector,&errors);
 for(size_t i=0;i<std::min(errors.size(),size_t(5));++i)std::cerr<<errors[i]<<"\n";
 if(!errors.empty())return 3;
 auto rules=lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany,lanelet::Participants::Vehicle);
 auto graph=lanelet::routing::RoutingGraph::build(*map,*rules);
 std::ifstream input(argv[2]);std::vector<lanelet::Id> ids;lanelet::Id id;
 while(input>>id)ids.push_back(id);
 for(size_t i=1;i<ids.size();++i){
  auto from=map->laneletLayer.get(ids[i-1]);auto to=map->laneletLayer.get(ids[i]);
  auto successors=graph->following(from,false);
  bool found=false;for(auto& l:successors)if(l.id()==to.id())found=true;
  if(!found){std::cerr<<"Missing routing successor "<<from.id()<<" -> "<<to.id()<<"\n";return 4;}
 }
 std::cout<<"Lanelet2 routing graph verified: "<<map->laneletLayer.size()<<" lanelets, "<<ids.size()-1<<" original route transitions\n";
}
