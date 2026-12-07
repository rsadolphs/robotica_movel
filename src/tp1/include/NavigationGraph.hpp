#ifndef NAVIGATIONGRAPH_HPP
#define NAVIGATIONGRAPH_HPP

#include "Mapping.hpp"

#include <vector>

enum class GraphNodeType
{
    Robot,
    Frontier,
    Junction,
    FrontierJunction
};

struct GraphNode
{
    float x;
    float y;
    GraphNodeType type;
};

struct GraphEdge
{
    std::size_t from;
    std::size_t to;
};

struct NavigationGraph
{
    std::vector<GraphNode> nodes;
    std::vector<GraphEdge> edges;
};

void updateNavigationGraph(
    const std::vector<std::vector<float>>& occupancyMap,
    const Position& robotPosition,
    const GridInfo& grid);

NavigationGraph getNavigationGraphSnapshot();

#endif // NAVIGATIONGRAPH_HPP
