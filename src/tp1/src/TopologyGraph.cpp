#include "NavigationGraph.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <numeric>
#include <queue>
#include <utility>
#include <vector>

namespace
{
constexpr float kFreeThreshold = 7.5f;
constexpr float kOccupiedThreshold = 10.0f;
constexpr float kJunctionTurnSuppressionDistance = 0.05f;
constexpr std::size_t kDefaultMinimumFrontierClusterSize = 5;
constexpr std::size_t kMaximumFrontierClusterSize = 1000000;

struct GridCell
{
    int row;
    int col;
};

struct GraphEdgeCandidate
{
    float distance;
    std::size_t from;
    std::size_t to;
};

std::mutex graphMutex;
NavigationGraph navigationGraph;
std::atomic<std::size_t> minimumFrontierClusterSize{
    kDefaultMinimumFrontierClusterSize};

bool isFree(float value)
{
    return std::isfinite(value) && value < kFreeThreshold;
}

bool isUnknown(float value)
{
    return std::isfinite(value) &&
           value >= kFreeThreshold &&
           value < kOccupiedThreshold;
}

bool isOccupied(float value)
{
    return !std::isfinite(value) || value >= kOccupiedThreshold;
}

std::vector<std::vector<GridCell>> collectComponents(
    const std::vector<std::vector<std::uint8_t>>& mask,
    int neighborRadius)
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

                        visited[nextRow][nextCol] = 1;
                        pending.push({nextRow, nextCol});
                    }
                }
            }
        }
    }

    return components;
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

std::vector<std::vector<std::uint8_t>> detectFrontiers(
    const std::vector<std::vector<float>>& map)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> frontiers(
        rows, std::vector<std::uint8_t>(columns, 0));

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (!isFree(map[row][col]))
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
                        nextCol < 0 || nextCol >= columns ||
                        isUnknown(map[nextRow][nextCol]))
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

std::vector<std::vector<std::uint8_t>> skeletonizeFreeSpace(
    const std::vector<std::vector<float>>& map)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> skeleton(
        rows, std::vector<std::uint8_t>(columns, 0));
    int minRow = rows;
    int maxRow = -1;
    int minCol = columns;
    int maxCol = -1;
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (!isFree(map[row][col]))
                continue;
            skeleton[row][col] = 1;
            minRow = std::min(minRow, row);
            maxRow = std::max(maxRow, row);
            minCol = std::min(minCol, col);
            maxCol = std::max(maxCol, col);
        }
    }

    if (maxRow < 0)
        return skeleton;

    std::vector<GridCell> cellsToDelete;
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int phase = 0; phase < 2; ++phase)
        {
            cellsToDelete.clear();
            for (int row = std::max(1, minRow);
                 row <= std::min(rows - 2, maxRow); ++row)
            {
                for (int col = std::max(1, minCol);
                     col <= std::min(columns - 2, maxCol); ++col)
                {
                    if (!skeleton[row][col])
                        continue;

                    const std::array<std::uint8_t, 8> neighbors = {
                        skeleton[row - 1][col],
                        skeleton[row - 1][col + 1],
                        skeleton[row][col + 1],
                        skeleton[row + 1][col + 1],
                        skeleton[row + 1][col],
                        skeleton[row + 1][col - 1],
                        skeleton[row][col - 1],
                        skeleton[row - 1][col - 1]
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

SkeletonNodeMasks classifySkeletonNodes(
    const std::vector<std::vector<std::uint8_t>>& skeleton)
{
    const int rows = static_cast<int>(skeleton.size());
    const int columns = rows > 0 ? static_cast<int>(skeleton.front().size()) : 0;
    SkeletonNodeMasks masks{
        std::vector<std::vector<std::uint8_t>>(
            rows, std::vector<std::uint8_t>(columns, 0)),
        std::vector<std::vector<std::uint8_t>>(
            rows, std::vector<std::uint8_t>(columns, 0))
    };
    constexpr int directions[8][2] = {
        {-1, 0}, {-1, 1}, {0, 1}, {1, 1},
        {1, 0}, {1, -1}, {0, -1}, {-1, -1}
    };

    for (int row = 1; row < rows - 1; ++row)
    {
        for (int col = 1; col < columns - 1; ++col)
        {
            if (!skeleton[row][col])
                continue;

            std::array<std::uint8_t, 8> neighbors{};
            for (std::size_t index = 0; index < neighbors.size(); ++index)
            {
                const int nextRow = row + directions[index][0];
                const int nextCol = col + directions[index][1];
                neighbors[index] = skeleton[nextRow][nextCol];
            }

            std::array<std::size_t, 8> connectedDirections{};
            std::size_t degree = 0;
            for (std::size_t index = 0; index < neighbors.size(); ++index)
            {
                if (!neighbors[index])
                    continue;

                const bool diagonal = directions[index][0] != 0 &&
                                      directions[index][1] != 0;
                if (diagonal &&
                    (neighbors[(index + neighbors.size() - 1) % neighbors.size()] ||
                     neighbors[(index + 1) % neighbors.size()]))
                {
                    continue;
                }
                connectedDirections[degree++] = index;
            }

            if (degree >= 3)
            {
                masks.branches[row][col] = 1;
            }
            else if (degree == 2)
            {
                const auto first = directions[connectedDirections[0]];
                const auto second = directions[connectedDirections[1]];
                const int dotProduct = first[0] * second[0] +
                                       first[1] * second[1];
                const float magnitude = std::sqrt(
                    (first[0] * first[0] + first[1] * first[1]) *
                    (second[0] * second[0] + second[1] * second[1]));
                if (dotProduct / magnitude > -0.5f)
                    masks.turns[row][col] = 1;
            }
        }
    }

    return masks;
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
    GridCell start,
    GridCell end)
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
                isOccupied(map[y][x]))
                return false;
        }

        if (x == end.col && y == end.row)
            return true;

        const int doubledError = 2 * error;
        if (doubledError >= dy)
        {
            error += dy;
            x += sx;
        }
        if (doubledError <= dx)
        {
            error += dx;
            y += sy;
        }
    }
}

void simplifyRedundantConnectors(
    NavigationGraph& graph,
    std::vector<GridCell>& nodeCells,
    const std::vector<std::vector<float>>& map)
{
    std::vector<bool> removed(graph.nodes.size(), false);
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (std::size_t node = 0; node < graph.nodes.size(); ++node)
        {
            if (removed[node] ||
                graph.nodes[node].type != GraphNodeType::Junction)
                continue;

            std::vector<std::size_t> neighbors;
            for (const GraphEdge& edge : graph.edges)
            {
                if (edge.from == node)
                    neighbors.push_back(edge.to);
                else if (edge.to == node)
                    neighbors.push_back(edge.from);
            }

            const bool canRemoveLeaf = neighbors.size() <= 1;
            const bool canRemoveShortcut =
                neighbors.size() == 2 &&
                hasClearLineOfSight(
                    map, nodeCells[neighbors[0]], nodeCells[neighbors[1]]);
            if (!canRemoveLeaf && !canRemoveShortcut)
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

            if (canRemoveShortcut)
            {
                const std::size_t from =
                    std::min(neighbors[0], neighbors[1]);
                const std::size_t to =
                    std::max(neighbors[0], neighbors[1]);
                const bool edgeExists = std::any_of(
                    graph.edges.begin(), graph.edges.end(),
                    [from, to](const GraphEdge& edge)
                    {
                        return std::min(edge.from, edge.to) == from &&
                               std::max(edge.from, edge.to) == to;
                    });
                if (!edgeExists)
                    graph.edges.push_back({from, to});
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

NavigationGraph buildGraph(
    const std::vector<std::vector<float>>& map,
    const Position& robot,
    const GridInfo& grid)
{
    NavigationGraph graph;
    graph.nodes.push_back({robot.x, robot.y, GraphNodeType::Robot});

    if (map.empty() || map.front().empty() || grid.passo <= 0.0f)
        return graph;

    const std::size_t minimumClusterSize =
        minimumFrontierClusterSize.load(std::memory_order_relaxed);
    const auto frontierMask = detectFrontiers(map);
    for (const auto& cluster : collectComponents(frontierMask, 2))
    {
        if (cluster.size() < minimumClusterSize)
            continue;
        graph.nodes.push_back(nodeAtComponentCenter(cluster, grid, GraphNodeType::Frontier));
    }

    const auto skeleton = skeletonizeFreeSpace(map);
    const SkeletonNodeMasks skeletonNodes = classifySkeletonNodes(skeleton);
    std::vector<GraphNode> branchNodes;
    const auto addJunctionNode = [&graph, &grid](const GraphNode& node)
    {
        auto existing = std::find_if(
            graph.nodes.begin(), graph.nodes.end(),
            [&node, &grid](const GraphNode& candidate)
            {
                return std::hypot(node.x - candidate.x, node.y - candidate.y) <=
                       2.0f * grid.passo;
            });
        if (existing == graph.nodes.end())
            graph.nodes.push_back(node);
        else if (existing->type == GraphNodeType::Frontier)
            *existing = node;
    };

    for (const auto& cluster : collectComponents(skeletonNodes.branches, 1))
    {
        const GraphNode node =
            nodeAtComponentCenter(cluster, grid, GraphNodeType::Junction);
        branchNodes.push_back(node);
        addJunctionNode(node);
    }

    for (const auto& cluster : collectComponents(skeletonNodes.turns, 1))
    {
        const GraphNode node =
            nodeAtComponentCenter(cluster, grid, GraphNodeType::Junction);
        const bool partOfBranch = std::any_of(
            branchNodes.begin(), branchNodes.end(),
            [&node](const GraphNode& branch)
            {
                return std::hypot(node.x - branch.x, node.y - branch.y) <=
                       kJunctionTurnSuppressionDistance;
            });
        if (!partOfBranch)
            addJunctionNode(node);
    }

    const int rows = static_cast<int>(map.size());
    const int columns = static_cast<int>(map.front().size());
    std::vector<GridCell> skeletonCells;
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (skeleton[row][col])
                skeletonCells.push_back({row, col});
        }
    }

    for (GraphNode& node : graph.nodes)
    {
        if (node.type != GraphNodeType::Frontier)
            continue;

        GridCell frontierCell{-1, -1};
        if (!worldToCell(node.x, node.y, grid, rows, columns, frontierCell))
            continue;

        GridCell nearestSkeleton{-1, -1};
        std::vector<std::pair<int, GridCell>> nearbySkeleton;
        nearbySkeleton.reserve(skeletonCells.size());
        for (const GridCell& cell : skeletonCells)
        {
            const int rowDifference = cell.row - frontierCell.row;
            const int colDifference = cell.col - frontierCell.col;
            const int distance = rowDifference * rowDifference +
                                 colDifference * colDifference;
            nearbySkeleton.push_back({distance, cell});
        }
        std::sort(
            nearbySkeleton.begin(), nearbySkeleton.end(),
            [](const auto& left, const auto& right)
            {
                return left.first < right.first;
            });
        for (const auto& candidate : nearbySkeleton)
        {
            if (hasClearLineOfSight(map, frontierCell, candidate.second))
            {
                nearestSkeleton = candidate.second;
                break;
            }
        }
        if (nearestSkeleton.row >= 0)
        {
            node.x = grid.inicio +
                     (nearestSkeleton.col + 0.5f) * grid.passo;
            node.y = grid.inicio +
                     (nearestSkeleton.row + 0.5f) * grid.passo;
        }
    }

    std::vector<GraphNode> uniqueNodes;
    std::vector<GridCell> uniqueCells;
    uniqueNodes.reserve(graph.nodes.size());
    uniqueCells.reserve(graph.nodes.size());
    const auto nodeTypePriority = [](GraphNodeType type)
    {
        switch (type)
        {
        case GraphNodeType::Robot: return 3;
        case GraphNodeType::Junction: return 2;
        case GraphNodeType::Frontier: return 1;
        }
        return 0;
    };
    for (const GraphNode& node : graph.nodes)
    {
        GridCell cell{-1, -1};
        const bool hasCell = worldToCell(node.x, node.y, grid, rows, columns, cell);
        auto duplicate = uniqueCells.end();
        if (hasCell)
        {
            duplicate = std::find_if(
                uniqueCells.begin(), uniqueCells.end(),
                [&cell](const GridCell& existing)
                {
                    return existing.row == cell.row && existing.col == cell.col;
                });
        }

        if (duplicate == uniqueCells.end())
        {
            uniqueNodes.push_back(node);
            uniqueCells.push_back(hasCell ? cell : GridCell{-1, -1});
            continue;
        }

        const std::size_t duplicateIndex =
            static_cast<std::size_t>(duplicate - uniqueCells.begin());
        if (nodeTypePriority(node.type) >
            nodeTypePriority(uniqueNodes[duplicateIndex].type))
        {
            uniqueNodes[duplicateIndex] = node;
            uniqueCells[duplicateIndex] = cell;
        }
    }
    graph.nodes = std::move(uniqueNodes);

    std::vector<GridCell> nodeCells;
    nodeCells = std::move(uniqueCells);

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

            if (!hasClearLineOfSight(map, nodeCells[from], nodeCells[to]))
                continue;

            const float dx = graph.nodes[to].x - graph.nodes[from].x;
            const float dy = graph.nodes[to].y - graph.nodes[from].y;
            candidates.push_back({std::hypot(dx, dy), from, to});
        }
    }

    std::sort(
        candidates.begin(), candidates.end(),
        [](const GraphEdgeCandidate& left, const GraphEdgeCandidate& right)
        {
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

    simplifyRedundantConnectors(graph, nodeCells, map);
    return graph;
}
} // namespace

void updateNavigationGraph(
    const std::vector<std::vector<float>>& occupancyMap,
    const Position& robotPosition,
    const GridInfo& grid)
{
    NavigationGraph updated =
        buildGraph(occupancyMap, robotPosition, grid);
    std::lock_guard<std::mutex> lock(graphMutex);
    navigationGraph = std::move(updated);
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

NavigationGraph getNavigationGraphSnapshot()
{
    std::lock_guard<std::mutex> lock(graphMutex);
    return navigationGraph;
}
