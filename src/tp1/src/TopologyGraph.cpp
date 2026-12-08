#include "NavigationGraph.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <queue>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{
constexpr float kDefaultFreeThreshold = 5.0f;
constexpr float kDefaultOccupiedThreshold = 10.0f;
constexpr std::size_t kDefaultMinimumFrontierClusterSize = 10;
constexpr std::size_t kMaximumFrontierClusterSize = 1000000;
constexpr int kFrontierDbscanEpsilonCells = 3;
constexpr std::size_t kFrontierDbscanMinimumPoints = 5;
constexpr int kMinimumSkeletonNeighborCount = 2;
constexpr int kSkeletonTurnTangentSampleCells = 3;
constexpr float kMinimumSkeletonTurnAngleDegrees = 30.0f;
constexpr int kDefaultConnectorMergeDistanceCells = 10;
constexpr int kMinimumConnectorMergeDistanceCells = 0;
constexpr int kMaximumConnectorMergeDistanceCells = 100;
constexpr int kUnknownSkeletonPaddingCells = 10;
constexpr int kOccupiedNeighborsToCloseSkeletonGap = 5;
constexpr int kDefaultMinimumPassageCells = 3;
constexpr int kMinimumPassageCells = 2;
constexpr int kMaximumPassageCells = 4;
constexpr float kMaximumShortcutPathStretch = 1.05f;
constexpr int kSkeletonDirections[8][2] = {
    {-1, 0}, {-1, 1}, {0, 1}, {1, 1},
    {1, 0}, {1, -1}, {0, -1}, {-1, -1}
};

struct GridCell
{
    int row;
    int col;
};

struct SkeletonBounds
{
    int minRow = 0;
    int maxRow = -1;
    int minCol = 0;
    int maxCol = -1;

    bool valid() const
    {
        return minRow <= maxRow && minCol <= maxCol;
    }

    bool contains(int row, int col) const
    {
        return row >= minRow && row <= maxRow &&
               col >= minCol && col <= maxCol;
    }
};

struct GraphEdgeCandidate
{
    float distance;
    std::size_t from;
    std::size_t to;
};

std::mutex graphMutex;
std::shared_ptr<const NavigationGraph> navigationGraph =
    std::make_shared<const NavigationGraph>();
std::uint64_t nextGraphNodeId = 0;
std::atomic<std::size_t> minimumFrontierClusterSize{
    kDefaultMinimumFrontierClusterSize};
std::atomic<int> minimumPassageCells{kDefaultMinimumPassageCells};
std::atomic<int> connectorMergeDistanceCells{
    kDefaultConnectorMergeDistanceCells};
std::atomic<std::uint32_t> packedCellThresholds{
    (static_cast<std::uint32_t>(kDefaultOccupiedThreshold * 10.0f) << 16u) |
    static_cast<std::uint32_t>(kDefaultFreeThreshold * 10.0f)};

bool nodeIdentityTypesMatch(GraphNodeType previous, GraphNodeType current)
{
    if (previous == GraphNodeType::Robot || current == GraphNodeType::Robot)
        return previous == GraphNodeType::Robot &&
               current == GraphNodeType::Robot;

    const auto isConnector = [](GraphNodeType type)
    {
        return type == GraphNodeType::Junction || type == GraphNodeType::Turn;
    };
    const auto isFrontier = [](GraphNodeType type)
    {
        return type == GraphNodeType::Frontier || type == GraphNodeType::Loop;
    };
    return (isConnector(previous) && isConnector(current)) ||
           (isFrontier(previous) && isFrontier(current));
}

void assignStableNodeIds(
    NavigationGraph& updated,
    const NavigationGraph& previous,
    float cellSize,
    std::uint64_t& nextId)
{
    struct MatchCandidate
    {
        float distance;
        std::size_t oldNode;
        std::size_t newNode;
    };

    const float maximumMatchDistance =
        std::max(0.005f, std::isfinite(cellSize) ? cellSize * 10.0f : 0.005f);
    std::vector<MatchCandidate> candidates;
    for (std::size_t oldNode = 0; oldNode < previous.nodes.size(); ++oldNode)
    {
        for (std::size_t newNode = 0; newNode < updated.nodes.size(); ++newNode)
        {
            if (!nodeIdentityTypesMatch(
                    previous.nodes[oldNode].type, updated.nodes[newNode].type))
                continue;

            const float distance = std::hypot(
                previous.nodes[oldNode].x - updated.nodes[newNode].x,
                previous.nodes[oldNode].y - updated.nodes[newNode].y);
            if (previous.nodes[oldNode].type == GraphNodeType::Robot ||
                distance <= maximumMatchDistance)
                candidates.push_back({distance, oldNode, newNode});
        }
    }

    std::sort(
        candidates.begin(), candidates.end(),
        [](const MatchCandidate& left, const MatchCandidate& right)
        {
            return left.distance < right.distance;
        });

    std::vector<bool> oldMatched(previous.nodes.size(), false);
    std::vector<bool> newMatched(updated.nodes.size(), false);
    for (const MatchCandidate& candidate : candidates)
    {
        if (oldMatched[candidate.oldNode] || newMatched[candidate.newNode])
            continue;
        updated.nodes[candidate.newNode].id =
            previous.nodes[candidate.oldNode].id;
        oldMatched[candidate.oldNode] = true;
        newMatched[candidate.newNode] = true;
    }

    for (std::size_t node = 0; node < updated.nodes.size(); ++node)
    {
        if (!newMatched[node])
            updated.nodes[node].id = nextId++;
    }
}

bool isFree(float value)
{
    return std::isfinite(value) &&
           value < getCellClassificationThresholds().freeBelow;
}

bool isUnknown(float value)
{
    const CellClassificationThresholds thresholds =
        getCellClassificationThresholds();
    return std::isfinite(value) &&
           value >= thresholds.freeBelow &&
           value < thresholds.occupiedFrom;
}

bool isOccupied(float value)
{
    return !std::isfinite(value) ||
           value >= getCellClassificationThresholds().occupiedFrom;
}

bool isValidPassage(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int row,
    int col,
    int rowStep,
    int colStep,
    int minimumCells);

std::vector<std::vector<GridCell>> collectComponents(
    const std::vector<std::vector<std::uint8_t>>& mask,
    int neighborRadius,
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int minimumPassageCells)
{
    const int rows = static_cast<int>(mask.size());
    const int columns = rows > 0 ? static_cast<int>(mask.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> visited(
        rows, std::vector<std::uint8_t>(columns, 0));
    std::vector<std::vector<GridCell>> components;

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (!mask[row][col] || visited[row][col])
                continue;

            components.emplace_back();
            auto& component = components.back();
            std::queue<GridCell> pending;
            pending.push({row, col});
            visited[row][col] = 1;

            while (!pending.empty())
            {
                const GridCell current = pending.front();
                pending.pop();
                component.push_back(current);

                for (int dy = -neighborRadius; dy <= neighborRadius; ++dy)
                {
                    for (int dx = -neighborRadius; dx <= neighborRadius; ++dx)
                    {
                        if (dx == 0 && dy == 0)
                            continue;

                        const int nextRow = current.row + dy;
                        const int nextCol = current.col + dx;
                        if (nextRow < 0 || nextRow >= rows ||
                            nextCol < 0 || nextCol >= columns ||
                            !mask[nextRow][nextCol] ||
                            visited[nextRow][nextCol])
                            continue;
                        if (!isValidPassage(
                                map, traversable, current.row, current.col,
                                dy, dx, minimumPassageCells))
                            continue;

                        visited[nextRow][nextCol] = 1;
                        pending.push({nextRow, nextCol});
                    }
                }
            }
        }
    }

    return components;
}

std::vector<std::vector<GridCell>> clusterFrontiersDbscan(
    const std::vector<std::vector<std::uint8_t>>& mask,
    std::size_t minimumClusterSize)
{
    const int rows = static_cast<int>(mask.size());
    const int columns = rows > 0 ? static_cast<int>(mask.front().size()) : 0;
    std::vector<GridCell> points;
    std::vector<std::vector<int>> pointIndices(
        rows, std::vector<int>(columns, -1));
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (!mask[row][col])
                continue;
            pointIndices[row][col] = static_cast<int>(points.size());
            points.push_back({row, col});
        }
    }

    if (points.empty())
        return {};

    const auto regionQuery = [&points, &pointIndices, rows, columns](
                                 std::size_t pointIndex)
    {
        std::vector<std::size_t> neighbors;
        const GridCell point = points[pointIndex];
        const int radiusSquared =
            kFrontierDbscanEpsilonCells * kFrontierDbscanEpsilonCells;
        for (int dy = -kFrontierDbscanEpsilonCells;
             dy <= kFrontierDbscanEpsilonCells; ++dy)
        {
            for (int dx = -kFrontierDbscanEpsilonCells;
                 dx <= kFrontierDbscanEpsilonCells; ++dx)
            {
                if (dx * dx + dy * dy > radiusSquared)
                    continue;

                const int row = point.row + dy;
                const int col = point.col + dx;
                if (row < 0 || row >= rows || col < 0 || col >= columns)
                    continue;
                const int neighbor = pointIndices[row][col];
                if (neighbor >= 0)
                    neighbors.push_back(static_cast<std::size_t>(neighbor));
            }
        }
        return neighbors;
    };

    constexpr int unvisited = -2;
    constexpr int noise = -1;
    std::vector<int> labels(points.size(), unvisited);
    std::vector<std::size_t> queuedGeneration(points.size(), 0);
    std::vector<std::vector<GridCell>> clusters;
    std::size_t generation = 0;

    for (std::size_t point = 0; point < points.size(); ++point)
    {
        if (labels[point] != unvisited)
            continue;

        const std::vector<std::size_t> initialNeighbors = regionQuery(point);
        if (initialNeighbors.size() < kFrontierDbscanMinimumPoints)
        {
            labels[point] = noise;
            continue;
        }

        const int clusterId = static_cast<int>(clusters.size());
        clusters.emplace_back();
        labels[point] = clusterId;
        ++generation;

        std::vector<std::size_t> seeds;
        for (const std::size_t neighbor : initialNeighbors)
        {
            if (queuedGeneration[neighbor] == generation)
                continue;
            queuedGeneration[neighbor] = generation;
            seeds.push_back(neighbor);
        }

        for (std::size_t cursor = 0; cursor < seeds.size(); ++cursor)
        {
            const std::size_t candidate = seeds[cursor];
            if (labels[candidate] == unvisited)
            {
                labels[candidate] = clusterId;
                const std::vector<std::size_t> neighbors =
                    regionQuery(candidate);
                if (neighbors.size() >= kFrontierDbscanMinimumPoints)
                {
                    for (const std::size_t neighbor : neighbors)
                    {
                        if (queuedGeneration[neighbor] == generation)
                            continue;
                        queuedGeneration[neighbor] = generation;
                        seeds.push_back(neighbor);
                    }
                }
            }
            else if (labels[candidate] == noise)
            {
                labels[candidate] = clusterId;
            }
        }
    }

    for (std::size_t point = 0; point < points.size(); ++point)
    {
        if (labels[point] >= 0)
            clusters[static_cast<std::size_t>(labels[point])].push_back(points[point]);
    }
    clusters.erase(
        std::remove_if(
            clusters.begin(), clusters.end(),
            [](const std::vector<GridCell>& cluster)
            {
                return cluster.empty();
            }),
        clusters.end());
    clusters.erase(
        std::remove_if(
            clusters.begin(), clusters.end(),
            [minimumClusterSize](const std::vector<GridCell>& cluster)
            {
                return cluster.size() < minimumClusterSize;
            }),
        clusters.end());
    return clusters;
}

GraphNode nodeAtComponentCenter(
    const std::vector<GridCell>& component,
    const GridInfo& grid,
    GraphNodeType type)
{
    float meanRow = 0.0f;
    float meanCol = 0.0f;
    for (const GridCell& cell : component)
    {
        meanRow += cell.row;
        meanCol += cell.col;
    }
    meanRow /= static_cast<float>(component.size());
    meanCol /= static_cast<float>(component.size());

    const GridCell closest = *std::min_element(
        component.begin(), component.end(),
        [meanRow, meanCol](const GridCell& a, const GridCell& b)
        {
            const float aRowDistance = a.row - meanRow;
            const float aColDistance = a.col - meanCol;
            const float bRowDistance = b.row - meanRow;
            const float bColDistance = b.col - meanCol;
            const float aDistance =
                aRowDistance * aRowDistance + aColDistance * aColDistance;
            const float bDistance =
                bRowDistance * bRowDistance + bColDistance * bColDistance;
            return aDistance < bDistance;
        });

    return {
        grid.inicio + (closest.col + 0.5f) * grid.passo,
        grid.inicio + (closest.row + 0.5f) * grid.passo,
        type
    };
}

void moveFrontierNodeToSkeletonIntersection(
    GraphNode& node,
    const std::vector<GridCell>& frontierCluster,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const GridInfo& grid)
{
    float meanRow = 0.0f;
    float meanCol = 0.0f;
    for (const GridCell& cell : frontierCluster)
    {
        meanRow += cell.row;
        meanCol += cell.col;
    }
    meanRow /= static_cast<float>(frontierCluster.size());
    meanCol /= static_cast<float>(frontierCluster.size());

    GridCell intersection{-1, -1};
    float minimumDistance = std::numeric_limits<float>::max();
    for (const GridCell& cell : frontierCluster)
    {
        if (!skeleton[cell.row][cell.col])
            continue;

        const float rowDifference = cell.row - meanRow;
        const float colDifference = cell.col - meanCol;
        const float distance =
            rowDifference * rowDifference + colDifference * colDifference;
        if (distance < minimumDistance)
        {
            minimumDistance = distance;
            intersection = cell;
        }
    }

    if (intersection.row < 0)
        return;

    node.x = grid.inicio + (intersection.col + 0.5f) * grid.passo;
    node.y = grid.inicio + (intersection.row + 0.5f) * grid.passo;
}

std::vector<std::vector<std::uint8_t>> detectFrontiers(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& knownMap)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> frontiers(
        rows, std::vector<std::uint8_t>(columns, 0));

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            const bool cellIsKnown =
                row < static_cast<int>(knownMap.size()) &&
                col < static_cast<int>(knownMap[row].size()) &&
                knownMap[row][col] != 0;
            if (!cellIsKnown || !isFree(map[row][col]))
                continue;

            for (int dy = -1; dy <= 1 && !frontiers[row][col]; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    if (dx == 0 && dy == 0)
                        continue;

                    const int nextRow = row + dy;
                    const int nextCol = col + dx;
                    if (nextRow < 0 || nextRow >= rows ||
                        nextCol < 0 || nextCol >= columns)
                    {
                        frontiers[row][col] = 1;
                        break;
                    }

                    const bool neighborIsKnown =
                        nextRow < static_cast<int>(knownMap.size()) &&
                        nextCol < static_cast<int>(knownMap[nextRow].size()) &&
                        knownMap[nextRow][nextCol] != 0;
                    if (!neighborIsKnown)
                    {
                        frontiers[row][col] = 1;
                        break;
                    }
                }
            }
        }
    }

    return frontiers;
}

SkeletonBounds findSkeletonBounds(
    const std::vector<std::vector<float>>& map)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    int minMappedRow = rows;
    int maxMappedRow = -1;
    int minMappedCol = columns;
    int maxMappedCol = -1;

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (isUnknown(map[row][col]))
                continue;

            minMappedRow = std::min(minMappedRow, row);
            maxMappedRow = std::max(maxMappedRow, row);
            minMappedCol = std::min(minMappedCol, col);
            maxMappedCol = std::max(maxMappedCol, col);
        }
    }

    if (maxMappedRow < 0)
        return {};

    return {
        std::max(1, minMappedRow - kUnknownSkeletonPaddingCells),
        std::min(rows - 2, maxMappedRow + kUnknownSkeletonPaddingCells),
        std::max(1, minMappedCol - kUnknownSkeletonPaddingCells),
        std::min(columns - 2, maxMappedCol + kUnknownSkeletonPaddingCells)
    };
}

bool isSmallOccupancyGap(
    const std::vector<std::vector<float>>& map,
    int row,
    int col)
{
    constexpr int directions[8][2] = {
        {-1, -1}, {-1, 0}, {-1, 1}, {0, 1},
        {1, 1}, {1, 0}, {1, -1}, {0, -1}
    };
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    int occupiedNeighbors = 0;
    for (const auto& direction : directions)
    {
        const int neighborRow = row + direction[0];
        const int neighborCol = col + direction[1];
        if (neighborRow >= 0 && neighborRow < rows &&
            neighborCol >= 0 && neighborCol < columns &&
            isOccupied(map[neighborRow][neighborCol]))
        {
            ++occupiedNeighbors;
        }
    }
    return occupiedNeighbors >= kOccupiedNeighborsToCloseSkeletonGap;
}

std::vector<std::vector<std::uint8_t>> makeSkeletonTraversabilityMask(
    const std::vector<std::vector<float>>& map,
    const SkeletonBounds& bounds)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> traversable(
        rows, std::vector<std::uint8_t>(columns, 0));
    for (int row = bounds.minRow; row <= bounds.maxRow; ++row)
    {
        for (int col = bounds.minCol; col <= bounds.maxCol; ++col)
        {
            if (!isOccupied(map[row][col]) &&
                !isSmallOccupancyGap(map, row, col))
                traversable[row][col] = 1;
        }
    }
    return traversable;
}

bool isValidOrthogonalPassage(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int row,
    int col,
    int rowStep,
    int colStep,
    int minimumCells)
{
    const int rows = static_cast<int>(traversable.size());
    const int columns =
        rows > 0 ? static_cast<int>(traversable.front().size()) : 0;
    const int nextRow = row + rowStep;
    const int nextCol = col + colStep;
    const auto isTraversable = [&traversable, rows, columns](
                                   int cellRow, int cellCol)
    {
        return cellRow >= 0 && cellRow < rows &&
               cellCol >= 0 && cellCol < columns &&
               traversable[cellRow][cellCol];
    };
    if (!isTraversable(row, col) || !isTraversable(nextRow, nextCol))
        return false;

    if (isFree(map[row][col]) == isFree(map[nextRow][nextCol]))
        return true;

    const int tangentRow = rowStep == 0 ? 1 : 0;
    const int tangentCol = colStep == 0 ? 1 : 0;
    const auto hasPassageWidth = [&](
                                     int centerRow, int centerCol)
    {
        int width = 1;
        for (const int direction : {-1, 1})
        {
            for (int step = 1; width < minimumCells; ++step)
            {
                const int sideRow =
                    centerRow + direction * step * tangentRow;
                const int sideCol =
                    centerCol + direction * step * tangentCol;
                if (!isTraversable(sideRow, sideCol))
                    break;
                ++width;
            }
        }
        return width >= minimumCells;
    };

    return hasPassageWidth(row, col) &&
           hasPassageWidth(nextRow, nextCol);
}

bool isValidPassage(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int row,
    int col,
    int rowStep,
    int colStep,
    int minimumCells)
{
    if (rowStep == 0 && colStep == 0)
        return true;
    if (rowStep == 0 || colStep == 0)
        return isValidOrthogonalPassage(
            map, traversable, row, col, rowStep, colStep, minimumCells);

    const int rows = static_cast<int>(traversable.size());
    const int columns =
        rows > 0 ? static_cast<int>(traversable.front().size()) : 0;
    const auto isTraversable = [&traversable, rows, columns](
                                   int cellRow, int cellCol)
    {
        return cellRow >= 0 && cellRow < rows &&
               cellCol >= 0 && cellCol < columns &&
               traversable[cellRow][cellCol];
    };
    if (static_cast<int>(isTraversable(row, col)) +
            static_cast<int>(isTraversable(row + rowStep, col)) +
            static_cast<int>(isTraversable(row, col + colStep)) +
            static_cast<int>(
                isTraversable(row + rowStep, col + colStep)) <
        minimumCells)
        return false;

    const bool horizontalRoute =
        isValidOrthogonalPassage(
            map, traversable, row, col, 0, colStep, minimumCells) &&
        isValidOrthogonalPassage(
            map, traversable, row, col + colStep,
            rowStep, 0, minimumCells);
    const bool verticalRoute =
        isValidOrthogonalPassage(
            map, traversable, row, col, rowStep, 0, minimumCells) &&
        isValidOrthogonalPassage(
            map, traversable, row + rowStep, col,
            0, colStep, minimumCells);
    return horizontalRoute || verticalRoute;
}

std::vector<std::vector<std::uint8_t>> skeletonizeNavigableSpace(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    const SkeletonBounds& bounds,
    int minimumCells)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> skeleton(
        rows, std::vector<std::uint8_t>(columns, 0));
    if (!bounds.valid())
        return skeleton;

    bool hasKnownFreeCell = false;
    for (int row = bounds.minRow; row <= bounds.maxRow; ++row)
    {
        for (int col = bounds.minCol; col <= bounds.maxCol; ++col)
        {
            hasKnownFreeCell = hasKnownFreeCell || isFree(map[row][col]);
            skeleton[row][col] = traversable[row][col];
        }
    }

    if (!hasKnownFreeCell)
        return skeleton;

    std::vector<GridCell> weakNavigableCells;
    for (int row = bounds.minRow; row <= bounds.maxRow; ++row)
    {
        for (int col = bounds.minCol; col <= bounds.maxCol; ++col)
        {
            if (!skeleton[row][col])
                continue;

            int navigableNeighbors = 0;
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    if ((dx != 0 || dy != 0) &&
                        skeleton[row + dy][col + dx] &&
                        isValidPassage(
                            map, traversable, row, col, dy, dx, minimumCells))
                    {
                        ++navigableNeighbors;
                    }
                }
            }
            if (navigableNeighbors < kMinimumSkeletonNeighborCount)
                weakNavigableCells.push_back({row, col});
        }
    }
    for (const GridCell& cell : weakNavigableCells)
        skeleton[cell.row][cell.col] = 0;

    std::vector<GridCell> cellsToDelete;
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int phase = 0; phase < 2; ++phase)
        {
            cellsToDelete.clear();
            for (int row = bounds.minRow; row <= bounds.maxRow; ++row)
            {
                for (int col = bounds.minCol; col <= bounds.maxCol; ++col)
                {
                    if (!skeleton[row][col])
                        continue;

                    const auto hasSkeletonNeighbor = [&](
                                                         int rowStep,
                                                         int colStep)
                    {
                        return skeleton[row + rowStep][col + colStep] &&
                               isValidPassage(
                                   map, traversable, row, col,
                                   rowStep, colStep, minimumCells);
                    };
                    const std::array<std::uint8_t, 8> neighbors = {
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(-1, 0)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(-1, 1)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(0, 1)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(1, 1)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(1, 0)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(1, -1)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(0, -1)),
                        static_cast<std::uint8_t>(hasSkeletonNeighbor(-1, -1))
                    };
                    const int neighborCount = static_cast<int>(
                        std::count(neighbors.begin(), neighbors.end(), 1));
                    if (neighborCount < 2 || neighborCount > 6)
                        continue;

                    int transitions = 0;
                    for (std::size_t index = 0; index < neighbors.size(); ++index)
                    {
                        const std::size_t next = (index + 1) % neighbors.size();
                        if (!neighbors[index] && neighbors[next])
                            ++transitions;
                    }
                    if (transitions != 1)
                        continue;

                    const bool north = neighbors[0];
                    const bool east = neighbors[2];
                    const bool south = neighbors[4];
                    const bool west = neighbors[6];
                    const bool shouldDelete = phase == 0
                        ? !(north && east && south) && !(east && south && west)
                        : !(north && east && west) && !(north && south && west);
                    if (shouldDelete)
                        cellsToDelete.push_back({row, col});
                }
            }

            if (!cellsToDelete.empty())
            {
                changed = true;
                for (const GridCell& cell : cellsToDelete)
                    skeleton[cell.row][cell.col] = 0;
            }
        }
    }

    return skeleton;
}

struct SkeletonNodeMasks
{
    std::vector<std::vector<std::uint8_t>> branches;
    std::vector<std::vector<std::uint8_t>> turns;
};

std::array<std::uint8_t, 8> skeletonNeighborsAt(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    GridCell cell,
    int minimumCells)
{
    std::array<std::uint8_t, 8> neighbors{};
    for (std::size_t index = 0; index < neighbors.size(); ++index)
    {
        const int rowStep = kSkeletonDirections[index][0];
        const int colStep = kSkeletonDirections[index][1];
        const int nextRow = cell.row + rowStep;
        const int nextCol = cell.col + colStep;
        if (nextRow < 0 || nextRow >= static_cast<int>(skeleton.size()) ||
            nextCol < 0 ||
            nextCol >= static_cast<int>(skeleton.front().size()))
            continue;
        neighbors[index] =
            skeleton[nextRow][nextCol] &&
            isValidPassage(
                map, traversable, cell.row, cell.col, rowStep, colStep,
                minimumCells);
    }
    return neighbors;
}

std::array<int, 8> effectiveSkeletonNeighborIndices(
    const std::array<std::uint8_t, 8>& neighbors,
    int& count)
{
    std::array<int, 8> indices{};
    indices.fill(-1);
    count = 0;
    for (std::size_t index = 0; index < neighbors.size(); ++index)
    {
        if (!neighbors[index])
            continue;

        const bool diagonal = kSkeletonDirections[index][0] != 0 &&
                              kSkeletonDirections[index][1] != 0;
        if (diagonal &&
            (neighbors[(index + neighbors.size() - 1) % neighbors.size()] ||
             neighbors[(index + 1) % neighbors.size()]))
            continue;

        indices[count++] = static_cast<int>(index);
    }
    return indices;
}

GridCell sampleSkeletonDirection(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    GridCell origin,
    int directionIndex,
    int minimumCells)
{
    GridCell previous = origin;
    GridCell current{
        origin.row + kSkeletonDirections[directionIndex][0],
        origin.col + kSkeletonDirections[directionIndex][1]
    };

    for (int step = 1; step < kSkeletonTurnTangentSampleCells; ++step)
    {
        const auto neighbors = skeletonNeighborsAt(
            map, skeleton, traversable, current, minimumCells);
        int neighborCount = 0;
        const auto indices =
            effectiveSkeletonNeighborIndices(neighbors, neighborCount);
        GridCell next{-1, -1};
        for (int index = 0; index < neighborCount; ++index)
        {
            const int direction = indices[index];
            const GridCell candidate{
                current.row + kSkeletonDirections[direction][0],
                current.col + kSkeletonDirections[direction][1]
            };
            if (candidate.row == previous.row &&
                candidate.col == previous.col)
                continue;
            if (next.row >= 0)
                return current;
            next = candidate;
        }
        if (next.row < 0)
            return current;
        previous = current;
        current = next;
    }
    return current;
}

float skeletonTurnAngleDegrees(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    GridCell cell,
    int minimumCells)
{
    const auto neighbors =
        skeletonNeighborsAt(map, skeleton, traversable, cell, minimumCells);
    int degree = 0;
    const auto indices =
        effectiveSkeletonNeighborIndices(neighbors, degree);
    if (degree != 2)
        return 0.0f;

    const GridCell first = sampleSkeletonDirection(
        map, skeleton, traversable, cell, indices[0], minimumCells);
    const GridCell second = sampleSkeletonDirection(
        map, skeleton, traversable, cell, indices[1], minimumCells);
    const float firstRow = static_cast<float>(first.row - cell.row);
    const float firstCol = static_cast<float>(first.col - cell.col);
    const float secondRow = static_cast<float>(second.row - cell.row);
    const float secondCol = static_cast<float>(second.col - cell.col);
    const float firstLength = std::hypot(firstRow, firstCol);
    const float secondLength = std::hypot(secondRow, secondCol);
    if (firstLength == 0.0f || secondLength == 0.0f)
        return 0.0f;

    const float straightness = std::clamp(
        -(firstRow * secondRow + firstCol * secondCol) /
            (firstLength * secondLength),
        -1.0f, 1.0f);
    constexpr float radiansToDegrees = 57.2957795f;
    return std::acos(straightness) * radiansToDegrees;
}

SkeletonNodeMasks classifySkeletonNodes(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int minimumCells)
{
    const int rows = static_cast<int>(skeleton.size());
    const int columns = rows > 0 ? static_cast<int>(skeleton.front().size()) : 0;
    SkeletonNodeMasks masks{
        std::vector<std::vector<std::uint8_t>>(
            rows, std::vector<std::uint8_t>(columns, 0)),
        std::vector<std::vector<std::uint8_t>>(
            rows, std::vector<std::uint8_t>(columns, 0))
    };

    for (int row = 1; row < rows - 1; ++row)
    {
        for (int col = 1; col < columns - 1; ++col)
        {
            if (!skeleton[row][col])
                continue;

            const GridCell cell{row, col};
            const auto neighbors =
                skeletonNeighborsAt(
                    map, skeleton, traversable, cell, minimumCells);
            int degree = 0;
            effectiveSkeletonNeighborIndices(neighbors, degree);
            if (degree >= 3)
            {
                masks.branches[row][col] = 1;
            }
            else if (degree == 2 &&
                     skeletonTurnAngleDegrees(
                         map, skeleton, traversable, cell, minimumCells) >=
                         kMinimumSkeletonTurnAngleDegrees)
            {
                masks.turns[row][col] = 1;
            }
        }
    }

    return masks;
}

int skeletonDegreeAt(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    GridCell cell,
    int minimumCells)
{
    const auto neighbors =
        skeletonNeighborsAt(map, skeleton, traversable, cell, minimumCells);
    int degree = 0;
    effectiveSkeletonNeighborIndices(neighbors, degree);
    return degree;
}

std::pair<int, int> localClearance(
    const std::vector<std::vector<float>>& map,
    GridCell cell,
    const SkeletonBounds& bounds)
{
    constexpr int directions[8][2] = {
        {-1, 0}, {-1, 1}, {0, 1}, {1, 1},
        {1, 0}, {1, -1}, {0, -1}, {-1, -1}
    };
    constexpr int maximumProbeDistance = 32;
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    int minimumClearance = maximumProbeDistance;
    int totalClearance = 0;

    for (const auto& direction : directions)
    {
        int clearance = 0;
        for (int step = 1; step <= maximumProbeDistance; ++step)
        {
            const int row = cell.row + direction[0] * step;
            const int col = cell.col + direction[1] * step;
            if (row < 0 || row >= rows || col < 0 || col >= columns ||
                !bounds.contains(row, col) || isOccupied(map[row][col]))
            {
                break;
            }
            ++clearance;
        }
        minimumClearance = std::min(minimumClearance, clearance);
        totalClearance += clearance;
    }

    return {minimumClearance, totalClearance};
}

GraphNode nodeAtSkeletonFeature(
    const std::vector<GridCell>& component,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    const std::vector<std::vector<float>>& map,
    const SkeletonBounds& bounds,
    const GridInfo& grid,
    int minimumPassageCells,
    GraphNodeType type)
{
    GridCell best = component.front();
    float bestFeatureStrength = -1.0f;
    std::pair<int, int> bestClearance{-1, -1};
    for (const GridCell& cell : component)
    {
        const float featureStrength =
            static_cast<float>(
                skeletonDegreeAt(map, skeleton, traversable, cell,
                                 minimumPassageCells));
        const std::pair<int, int> clearance =
            localClearance(map, cell, bounds);
        if (featureStrength > bestFeatureStrength ||
            (featureStrength == bestFeatureStrength &&
             clearance > bestClearance))
        {
            best = cell;
            bestFeatureStrength = featureStrength;
            bestClearance = clearance;
        }
    }

    return {
        grid.inicio + (best.col + 0.5f) * grid.passo,
        grid.inicio + (best.row + 0.5f) * grid.passo,
        type
    };
}

GraphNode nodeAtSkeletonTurn(
    const std::vector<GridCell>& component,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    const std::vector<std::vector<float>>& map,
    const SkeletonBounds& bounds,
    const GridInfo& grid,
    int minimumPassageCells)
{
    GridCell best = component.front();
    float bestTurnAngle = -1.0f;
    std::pair<int, int> bestClearance{-1, -1};
    for (const GridCell& cell : component)
    {
        const float turnAngle = skeletonTurnAngleDegrees(
            map, skeleton, traversable, cell, minimumPassageCells);
        const std::pair<int, int> clearance =
            localClearance(map, cell, bounds);
        if (turnAngle > bestTurnAngle ||
            (turnAngle == bestTurnAngle && clearance > bestClearance))
        {
            best = cell;
            bestTurnAngle = turnAngle;
            bestClearance = clearance;
        }
    }

    return {
        grid.inicio + (best.col + 0.5f) * grid.passo,
        grid.inicio + (best.row + 0.5f) * grid.passo,
        GraphNodeType::Turn
    };
}

bool worldToCell(
    float x,
    float y,
    const GridInfo& grid,
    int rows,
    int columns,
    GridCell& cell)
{
    if (grid.passo <= 0.0f)
        return false;

    cell.col = static_cast<int>(std::floor((x - grid.inicio) / grid.passo));
    cell.row = static_cast<int>(std::floor((y - grid.inicio) / grid.passo));
    return cell.row >= 0 && cell.row < rows &&
           cell.col >= 0 && cell.col < columns;
}

bool hasClearLineOfSight(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    GridCell start,
    GridCell end,
    int minimumPassageCells)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    int x = start.col;
    int y = start.row;
    const int dx = std::abs(end.col - start.col);
    const int sx = start.col < end.col ? 1 : -1;
    const int dy = -std::abs(end.row - start.row);
    const int sy = start.row < end.row ? 1 : -1;
    int error = dx + dy;

    while (true)
    {
        const bool endpoint =
            (x == start.col && y == start.row) ||
            (x == end.col && y == end.row);
        if (!endpoint)
        {
            if (y < 0 || y >= rows || x < 0 || x >= columns ||
                isOccupied(map[y][x]) || isSmallOccupancyGap(map, y, x))
                return false;
        }

        if (x == end.col && y == end.row)
            return true;

        const int doubledError = 2 * error;
        int nextX = x;
        int nextY = y;
        if (doubledError >= dy)
        {
            error += dy;
            nextX += sx;
        }
        if (doubledError <= dx)
        {
            error += dx;
            nextY += sy;
        }
        if (!isValidPassage(
                map, traversable, y, x, nextY - y, nextX - x,
                minimumPassageCells))
            return false;
        x = nextX;
        y = nextY;
    }
}

void simplifyRedundantConnectors(
    NavigationGraph& graph,
    std::vector<GridCell>& nodeCells,
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& skeleton,
    const std::vector<std::vector<std::uint8_t>>& traversable,
    int minimumPassageCells)
{
    std::vector<bool> removed(graph.nodes.size(), false);
    const auto isConnector = [](GraphNodeType type)
    {
        return type == GraphNodeType::Junction ||
               type == GraphNodeType::Turn;
    };
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (std::size_t node = 0; node < graph.nodes.size(); ++node)
        {
            if (removed[node] || !isConnector(graph.nodes[node].type))
                continue;

            std::vector<std::size_t> neighbors;
            std::size_t degreeWithoutRobot = 0;
            for (const GraphEdge& edge : graph.edges)
            {
                if (edge.from == node)
                {
                    neighbors.push_back(edge.to);
                    if (graph.nodes[edge.to].type != GraphNodeType::Robot)
                        ++degreeWithoutRobot;
                }
                else if (edge.to == node)
                {
                    neighbors.push_back(edge.from);
                    if (graph.nodes[edge.from].type != GraphNodeType::Robot)
                        ++degreeWithoutRobot;
                }
            }

            const bool connectorNeighborsHaveShortcut =
                neighbors.size() == 2 &&
                isConnector(graph.nodes[neighbors[0]].type) &&
                isConnector(graph.nodes[neighbors[1]].type) &&
                nodeCells[neighbors[0]].row >= 0 &&
                nodeCells[neighbors[1]].row >= 0 &&
                hasClearLineOfSight(
                    map, traversable, nodeCells[neighbors[0]],
                    nodeCells[neighbors[1]], minimumPassageCells);

            const bool isTurn =
                graph.nodes[node].type == GraphNodeType::Turn;
            if (degreeWithoutRobot > 2 ||
                (isTurn && !connectorNeighborsHaveShortcut) ||
                (!isTurn && nodeCells[node].row >= 0 &&
                 skeletonDegreeAt(
                     map, skeleton, traversable, nodeCells[node],
                     minimumPassageCells) >= 3 &&
                 !connectorNeighborsHaveShortcut))
                continue;

            removed[node] = true;
            graph.edges.erase(
                std::remove_if(
                    graph.edges.begin(), graph.edges.end(),
                    [node](const GraphEdge& edge)
                    {
                        return edge.from == node || edge.to == node;
                    }),
                graph.edges.end());

            std::vector<GraphEdgeCandidate> shortcuts;
            for (std::size_t first = 0; first < neighbors.size(); ++first)
            {
                for (std::size_t second = first + 1;
                     second < neighbors.size(); ++second)
                {
                    const std::size_t from = neighbors[first];
                    const std::size_t to = neighbors[second];
                    if (!connectorNeighborsHaveShortcut &&
                        !hasClearLineOfSight(
                            map, traversable, nodeCells[from], nodeCells[to],
                            minimumPassageCells))
                        continue;

                    const float dx = graph.nodes[to].x - graph.nodes[from].x;
                    const float dy = graph.nodes[to].y - graph.nodes[from].y;
                    shortcuts.push_back({std::hypot(dx, dy), from, to});
                }
            }
            std::sort(
                shortcuts.begin(), shortcuts.end(),
                [](const GraphEdgeCandidate& left,
                   const GraphEdgeCandidate& right)
                {
                    return left.distance < right.distance;
                });

            std::vector<std::size_t> neighborComponents(neighbors.size());
            std::iota(neighborComponents.begin(), neighborComponents.end(), 0);
            const auto findNeighborComponent = [&neighborComponents](
                                                   std::size_t component)
            {
                while (neighborComponents[component] != component)
                {
                    neighborComponents[component] =
                        neighborComponents[neighborComponents[component]];
                    component = neighborComponents[component];
                }
                return component;
            };
            for (const GraphEdgeCandidate& shortcut : shortcuts)
            {
                const auto fromNeighbor = static_cast<std::size_t>(
                    std::find(neighbors.begin(), neighbors.end(), shortcut.from) -
                    neighbors.begin());
                const auto toNeighbor = static_cast<std::size_t>(
                    std::find(neighbors.begin(), neighbors.end(), shortcut.to) -
                    neighbors.begin());
                const std::size_t fromComponent =
                    findNeighborComponent(fromNeighbor);
                const std::size_t toComponent =
                    findNeighborComponent(toNeighbor);
                if (fromComponent == toComponent)
                    continue;

                neighborComponents[fromComponent] = toComponent;
                const bool edgeExists = std::any_of(
                    graph.edges.begin(), graph.edges.end(),
                    [&shortcut](const GraphEdge& edge)
                    {
                        return (edge.from == shortcut.from &&
                                edge.to == shortcut.to) ||
                               (edge.from == shortcut.to &&
                                edge.to == shortcut.from);
                    });
                if (!edgeExists)
                    graph.edges.push_back({shortcut.from, shortcut.to});
            }

            changed = true;
            break;
        }
    }

    std::vector<std::size_t> remappedIndices(graph.nodes.size(), graph.nodes.size());
    std::vector<GraphNode> remainingNodes;
    std::vector<GridCell> remainingCells;
    remainingNodes.reserve(graph.nodes.size());
    remainingCells.reserve(nodeCells.size());
    for (std::size_t index = 0; index < graph.nodes.size(); ++index)
    {
        if (removed[index])
            continue;
        remappedIndices[index] = remainingNodes.size();
        remainingNodes.push_back(graph.nodes[index]);
        remainingCells.push_back(nodeCells[index]);
    }

    for (GraphEdge& edge : graph.edges)
    {
        edge.from = remappedIndices[edge.from];
        edge.to = remappedIndices[edge.to];
    }
    graph.nodes = std::move(remainingNodes);
    nodeCells = std::move(remainingCells);
}

void mergeNearbyConnectors(
    NavigationGraph& graph,
    std::vector<GridCell>& nodeCells,
    float cellSize,
    int mergeDistanceCells)
{
    const std::size_t nodeCount = graph.nodes.size();
    if (nodeCount < 2 || mergeDistanceCells <= 0 ||
        !std::isfinite(cellSize) || cellSize <= 0.0f)
        return;

    const auto isConnector = [](GraphNodeType type)
    {
        return type == GraphNodeType::Junction || type == GraphNodeType::Turn;
    };
    std::vector<std::size_t> representatives(nodeCount);
    std::iota(representatives.begin(), representatives.end(), 0);
    const auto findRepresentative = [&representatives](std::size_t node)
    {
        while (representatives[node] != node)
        {
            representatives[node] = representatives[representatives[node]];
            node = representatives[node];
        }
        return node;
    };
    const float maximumDistance =
        static_cast<float>(mergeDistanceCells) * cellSize;

    for (std::size_t first = 0; first < nodeCount; ++first)
    {
        if (!isConnector(graph.nodes[first].type))
            continue;

        for (std::size_t second = first + 1; second < nodeCount; ++second)
        {
            if (!isConnector(graph.nodes[second].type))
                continue;

            const std::size_t firstRepresentative =
                findRepresentative(first);
            const std::size_t secondRepresentative =
                findRepresentative(second);
            if (firstRepresentative == secondRepresentative)
                continue;
            if (std::hypot(
                    graph.nodes[firstRepresentative].x -
                        graph.nodes[secondRepresentative].x,
                    graph.nodes[firstRepresentative].y -
                        graph.nodes[secondRepresentative].y) >
                maximumDistance)
                continue;

            representatives[secondRepresentative] = firstRepresentative;
        }
    }

    std::vector<std::size_t> remappedIndices(nodeCount, nodeCount);
    std::vector<GraphNode> mergedNodes;
    std::vector<GridCell> mergedCells;
    mergedNodes.reserve(nodeCount);
    mergedCells.reserve(nodeCount);
    for (std::size_t node = 0; node < nodeCount; ++node)
    {
        const std::size_t representative = findRepresentative(node);
        if (remappedIndices[representative] == nodeCount)
        {
            remappedIndices[representative] = mergedNodes.size();
            mergedNodes.push_back(graph.nodes[representative]);
            mergedCells.push_back(nodeCells[representative]);
        }
        remappedIndices[node] = remappedIndices[representative];
    }

    std::vector<bool> mergedContainsJunction(nodeCount, false);
    for (std::size_t node = 0; node < nodeCount; ++node)
    {
        if (graph.nodes[node].type == GraphNodeType::Junction)
            mergedContainsJunction[findRepresentative(node)] = true;
    }
    for (std::size_t node = 0; node < nodeCount; ++node)
    {
        if (findRepresentative(node) == node &&
            mergedContainsJunction[node])
            graph.nodes[node].type = GraphNodeType::Junction;
    }

    std::vector<GraphEdge> mergedEdges;
    mergedEdges.reserve(graph.edges.size());
    for (const GraphEdge& edge : graph.edges)
    {
        const std::size_t from = remappedIndices[edge.from];
        const std::size_t to = remappedIndices[edge.to];
        if (from == to)
            continue;

        const bool duplicate = std::any_of(
            mergedEdges.begin(), mergedEdges.end(),
            [from, to](const GraphEdge& existing)
            {
                return (existing.from == from && existing.to == to) ||
                       (existing.from == to && existing.to == from);
            });
        if (!duplicate)
            mergedEdges.push_back({from, to});
    }

    graph.nodes = std::move(mergedNodes);
    graph.edges = std::move(mergedEdges);
    nodeCells = std::move(mergedCells);
}

void classifyLoopFrontiers(NavigationGraph& graph)
{
    for (std::size_t node = 0; node < graph.nodes.size(); ++node)
    {
        if (graph.nodes[node].type != GraphNodeType::Frontier)
            continue;

        std::size_t degreeWithoutRobot = 0;
        for (const GraphEdge& edge : graph.edges)
        {
            std::size_t neighbor = graph.nodes.size();
            if (edge.from == node)
                neighbor = edge.to;
            else if (edge.to == node)
                neighbor = edge.from;

            if (neighbor < graph.nodes.size() &&
                graph.nodes[neighbor].type != GraphNodeType::Robot)
                ++degreeWithoutRobot;
        }

        if (degreeWithoutRobot == 2)
            graph.nodes[node].type = GraphNodeType::Loop;
    }
}

NavigationGraph buildGraph(
    const std::vector<std::vector<float>>& map,
    const std::vector<std::vector<std::uint8_t>>& knownMap,
    const Position& robot,
    const GridInfo& grid)
{
    NavigationGraph graph;
    graph.nodes.push_back({robot.x, robot.y, GraphNodeType::Robot});

    if (map.empty() || map.front().empty() || grid.passo <= 0.0f)
        return graph;

    const std::size_t minimumClusterSize =
        minimumFrontierClusterSize.load(std::memory_order_relaxed);
    const auto frontierMask = detectFrontiers(map, knownMap);
    const auto frontierClusters =
        clusterFrontiersDbscan(frontierMask, minimumClusterSize);
    for (const auto& cluster : frontierClusters)
    {
        graph.nodes.push_back(nodeAtComponentCenter(cluster, grid, GraphNodeType::Frontier));
    }

    const int currentMinimumPassageCells =
        minimumPassageCells.load(std::memory_order_relaxed);
    const SkeletonBounds skeletonBounds = findSkeletonBounds(map);
    const auto traversable =
        makeSkeletonTraversabilityMask(map, skeletonBounds);
    const auto skeleton =
        skeletonizeNavigableSpace(
            map, traversable, skeletonBounds, currentMinimumPassageCells);
    auto mappedFreeSkeleton = skeleton;
    for (int row = 0; row < static_cast<int>(map.size()); ++row)
    {
        for (int col = 0; col < static_cast<int>(map[row].size()); ++col)
        {
            if (!isFree(map[row][col]))
                mappedFreeSkeleton[row][col] = 0;
        }
    }

    const SkeletonNodeMasks skeletonNodes =
        classifySkeletonNodes(
            map, mappedFreeSkeleton, traversable,
            currentMinimumPassageCells);
    const int currentConnectorMergeDistanceCells =
        connectorMergeDistanceCells.load(std::memory_order_relaxed);

    for (const auto& cluster :
         collectComponents(
             skeletonNodes.branches, 1, map, traversable,
             currentMinimumPassageCells))
    {
        const GraphNode node =
            nodeAtSkeletonFeature(
                cluster, mappedFreeSkeleton, traversable, map, skeletonBounds,
                grid, currentMinimumPassageCells,
                GraphNodeType::Junction);
        graph.nodes.push_back(node);
    }

    for (const auto& cluster :
         collectComponents(
             skeletonNodes.turns, 1, map, traversable,
             currentMinimumPassageCells))
    {
        graph.nodes.push_back(nodeAtSkeletonTurn(
            cluster, mappedFreeSkeleton, traversable, map, skeletonBounds,
            grid, currentMinimumPassageCells));
    }

    const int rows = static_cast<int>(map.size());
    const int columns = static_cast<int>(map.front().size());
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (skeleton[row][col])
            {
                graph.skeleton.push_back({
                    grid.inicio + (col + 0.5f) * grid.passo,
                    grid.inicio + (row + 0.5f) * grid.passo
                });
            }
        }
    }

    for (std::size_t index = 0; index < frontierClusters.size(); ++index)
    {
        moveFrontierNodeToSkeletonIntersection(
            graph.nodes[index + 1], frontierClusters[index], skeleton, grid);
    }

    std::vector<GridCell> nodeCells;
    nodeCells.reserve(graph.nodes.size());
    for (const GraphNode& node : graph.nodes)
    {
        GridCell cell{-1, -1};
        if (!worldToCell(node.x, node.y, grid, rows, columns, cell))
            cell = {-1, -1};
        nodeCells.push_back(cell);
    }

    std::vector<GraphEdgeCandidate> candidates;
    for (std::size_t from = 0; from < graph.nodes.size(); ++from)
    {
        if (nodeCells[from].row < 0)
            continue;

        for (std::size_t to = from + 1; to < graph.nodes.size(); ++to)
        {
            if (nodeCells[to].row < 0 ||
                (nodeCells[from].row == nodeCells[to].row &&
                 nodeCells[from].col == nodeCells[to].col))
                continue;

            if (!hasClearLineOfSight(
                    map, traversable, nodeCells[from], nodeCells[to],
                    currentMinimumPassageCells))
                continue;

            const float dx = graph.nodes[to].x - graph.nodes[from].x;
            const float dy = graph.nodes[to].y - graph.nodes[from].y;
            candidates.push_back({std::hypot(dx, dy), from, to});
        }
    }

    std::sort(
        candidates.begin(), candidates.end(),
        [&graph](const GraphEdgeCandidate& left,
                 const GraphEdgeCandidate& right)
        {
            const bool leftTouchesRobot =
                graph.nodes[left.from].type == GraphNodeType::Robot ||
                graph.nodes[left.to].type == GraphNodeType::Robot;
            const bool rightTouchesRobot =
                graph.nodes[right.from].type == GraphNodeType::Robot ||
                graph.nodes[right.to].type == GraphNodeType::Robot;
            if (leftTouchesRobot != rightTouchesRobot)
                return !leftTouchesRobot;
            return left.distance < right.distance;
        });

    std::vector<std::size_t> components(graph.nodes.size());
    std::iota(components.begin(), components.end(), 0);
    const auto findComponent = [&components](std::size_t node)
    {
        while (components[node] != node)
        {
            components[node] = components[components[node]];
            node = components[node];
        }
        return node;
    };

    for (const GraphEdgeCandidate& candidate : candidates)
    {
        const std::size_t fromComponent = findComponent(candidate.from);
        const std::size_t toComponent = findComponent(candidate.to);
        if (fromComponent == toComponent)
            continue;

        components[fromComponent] = toComponent;
        graph.edges.push_back({candidate.from, candidate.to});
    }

    std::vector<std::vector<std::pair<std::size_t, float>>> adjacency(
        graph.nodes.size());
    const auto addAdjacencyEdge = [&graph, &adjacency](const GraphEdge& edge)
    {
        const GraphNode& from = graph.nodes[edge.from];
        const GraphNode& to = graph.nodes[edge.to];
        const float distance = std::hypot(to.x - from.x, to.y - from.y);
        adjacency[edge.from].emplace_back(edge.to, distance);
        adjacency[edge.to].emplace_back(edge.from, distance);
    };
    for (const GraphEdge& edge : graph.edges)
        addAdjacencyEdge(edge);

    const auto shortestPathDistance =
        [&adjacency](std::size_t source, std::size_t target)
    {
        using QueueEntry = std::pair<float, std::size_t>;
        std::vector<float> distances(
            adjacency.size(), std::numeric_limits<float>::infinity());
        std::priority_queue<
            QueueEntry, std::vector<QueueEntry>,
            std::greater<QueueEntry>> pending;
        distances[source] = 0.0f;
        pending.emplace(0.0f, source);

        while (!pending.empty())
        {
            const auto [distance, node] = pending.top();
            pending.pop();
            if (distance > distances[node])
                continue;
            if (node == target)
                return distance;

            for (const auto& [neighbor, edgeDistance] : adjacency[node])
            {
                const float nextDistance = distance + edgeDistance;
                if (nextDistance >= distances[neighbor])
                    continue;
                distances[neighbor] = nextDistance;
                pending.emplace(nextDistance, neighbor);
            }
        }
        return std::numeric_limits<float>::infinity();
    };

    std::vector<GraphEdgeCandidate> shortcutCandidates = candidates;
    std::sort(
        shortcutCandidates.begin(), shortcutCandidates.end(),
        [](const GraphEdgeCandidate& left, const GraphEdgeCandidate& right)
        {
            return left.distance < right.distance;
        });
    for (const GraphEdgeCandidate& candidate : shortcutCandidates)
    {
        const float existingPathDistance =
            shortestPathDistance(candidate.from, candidate.to);
        if (existingPathDistance <=
            candidate.distance * kMaximumShortcutPathStretch)
            continue;

        const GraphEdge edge{candidate.from, candidate.to};
        graph.edges.push_back(edge);
        addAdjacencyEdge(edge);
    }

    simplifyRedundantConnectors(
        graph, nodeCells, map, mappedFreeSkeleton, traversable,
        currentMinimumPassageCells);
    mergeNearbyConnectors(
        graph, nodeCells, grid.passo,
        currentConnectorMergeDistanceCells);
    classifyLoopFrontiers(graph);
    return graph;
}
} // namespace

void updateNavigationGraph(
    const std::vector<std::vector<float>>& occupancyMap,
    const std::vector<std::vector<std::uint8_t>>& knownMap,
    const Position& robotPosition,
    const GridInfo& grid,
    std::uint64_t inputRevision)
{
    NavigationGraph updated =
        buildGraph(occupancyMap, knownMap, robotPosition, grid);
    updated.inputRevision = inputRevision;
    std::lock_guard<std::mutex> lock(graphMutex);
    assignStableNodeIds(
        updated, *navigationGraph, grid.passo, nextGraphNodeId);
    auto snapshot =
        std::make_shared<const NavigationGraph>(std::move(updated));
    navigationGraph = std::move(snapshot);
}

void setMinimumFrontierClusterSize(std::size_t minimumSize)
{
    minimumFrontierClusterSize.store(
        std::clamp(minimumSize, std::size_t{1}, kMaximumFrontierClusterSize),
        std::memory_order_relaxed);
}

std::size_t getMinimumFrontierClusterSize()
{
    return minimumFrontierClusterSize.load(std::memory_order_relaxed);
}

void setMinimumPassageCells(int minimumCells)
{
    minimumPassageCells.store(
        std::clamp(
            minimumCells, kMinimumPassageCells, kMaximumPassageCells),
        std::memory_order_relaxed);
}

int getMinimumPassageCells()
{
    return minimumPassageCells.load(std::memory_order_relaxed);
}

void setConnectorMergeDistanceCells(int distanceCells)
{
    connectorMergeDistanceCells.store(
        std::clamp(
            distanceCells,
            kMinimumConnectorMergeDistanceCells,
            kMaximumConnectorMergeDistanceCells),
        std::memory_order_relaxed);
}

int getConnectorMergeDistanceCells()
{
    return connectorMergeDistanceCells.load(std::memory_order_relaxed);
}

CellClassificationThresholds getCellClassificationThresholds()
{
    const std::uint32_t packed =
        packedCellThresholds.load(std::memory_order_relaxed);
    return {
        static_cast<float>(packed & 0xFFFFu) / 10.0f,
        static_cast<float>(packed >> 16u) / 10.0f
    };
}

bool setCellClassificationThresholds(
    float freeBelow,
    float occupiedFrom)
{
    if (!std::isfinite(freeBelow) || !std::isfinite(occupiedFrom) ||
        freeBelow < 0.0f || freeBelow > 15.0f ||
        occupiedFrom < 0.0f || occupiedFrom > 15.0f ||
        freeBelow >= occupiedFrom)
        return false;

    const auto freeTenths = static_cast<std::uint32_t>(
        std::lround(freeBelow * 10.0f));
    const auto occupiedTenths = static_cast<std::uint32_t>(
        std::lround(occupiedFrom * 10.0f));
    if (freeTenths >= occupiedTenths)
        return false;
    packedCellThresholds.store(
        (occupiedTenths << 16u) | freeTenths,
        std::memory_order_relaxed);
    return true;
}

std::shared_ptr<const NavigationGraph> getNavigationGraphSnapshot()
{
    std::lock_guard<std::mutex> lock(graphMutex);
    return navigationGraph;
}
