#ifndef NAVIGATIONGRAPH_HPP
#define NAVIGATIONGRAPH_HPP

#include "Mapping.hpp"

#include <cstddef>
#include <vector>

enum class GraphNodeType
{
    Robot,
    Frontier,
    Junction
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

void setMinimumFrontierClusterSize(std::size_t minimumSize);
std::size_t getMinimumFrontierClusterSize();
NavigationGraph getNavigationGraphSnapshot();

#endif // NAVIGATIONGRAPH_HPP
