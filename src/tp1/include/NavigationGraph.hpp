#ifndef NAVIGATIONGRAPH_HPP
#define NAVIGATIONGRAPH_HPP

#include "Mapping.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

enum class GraphNodeType
{
    Robot,
    Frontier,
    Junction,
    Turn,
    Loop
};

struct GraphNode
{
    float x;
    float y;
    GraphNodeType type;
    std::uint64_t id = 0;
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
    std::vector<CellCenter> skeleton;
    std::uint64_t inputRevision = 0;
};

struct CellClassificationThresholds
{
    float freeBelow;
    float occupiedFrom;
};

void updateNavigationGraph(
    const std::vector<std::vector<float>>& occupancyMap,
    const std::vector<std::vector<std::uint8_t>>& knownMap,
    const Position& robotPosition,
    const GridInfo& grid,
    std::uint64_t inputRevision = 0);

void setMinimumFrontierClusterSize(std::size_t minimumSize);
std::size_t getMinimumFrontierClusterSize();
void setMinimumPassageCells(int minimumCells);
int getMinimumPassageCells();
void setConnectorMergeDistanceCells(int distanceCells);
int getConnectorMergeDistanceCells();
CellClassificationThresholds getCellClassificationThresholds();
bool setCellClassificationThresholds(float freeBelow, float occupiedFrom);
std::shared_ptr<const NavigationGraph> getNavigationGraphSnapshot();

#endif // NAVIGATIONGRAPH_HPP
