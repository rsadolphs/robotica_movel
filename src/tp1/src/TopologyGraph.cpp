#include "NavigationGraph.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
constexpr float kFreeThreshold = 7.5f;
constexpr float kOccupiedThreshold = 10.0f;

struct GridCell
{
    int row;
    int col;
};

std::mutex graphMutex;
NavigationGraph navigationGraph;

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

std::size_t cellIndex(int row, int col, int columns)
{
    return static_cast<std::size_t>(row) * columns + col;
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

std::vector<std::vector<std::uint8_t>> detectTurnsAndJunctions(
    const std::vector<std::vector<float>>& map)
{
    const int rows = static_cast<int>(map.size());
    const int columns = rows > 0 ? static_cast<int>(map.front().size()) : 0;
    std::vector<std::vector<std::uint8_t>> candidates(
        rows, std::vector<std::uint8_t>(columns, 0));
    constexpr int directions[8][2] = {
        {-1, -1}, {-1, 0}, {-1, 1}, {0, -1},
        {0, 1}, {1, -1}, {1, 0}, {1, 1}
    };

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < columns; ++col)
        {
            if (!isFree(map[row][col]))
                continue;

            std::array<std::pair<int, int>, 8> neighbors;
            std::size_t neighborCount = 0;
            for (const auto& direction : directions)
            {
                const int nextRow = row + direction[0];
                const int nextCol = col + direction[1];
                if (nextRow >= 0 && nextRow < rows &&
                    nextCol >= 0 && nextCol < columns &&
                    isFree(map[nextRow][nextCol]))
                {
                    neighbors[neighborCount++] = {direction[0], direction[1]};
                }
            }

            if (neighborCount >= 3)
            {
                candidates[row][col] = 1;
            }
            else if (neighborCount == 2)
            {
                const auto& a = neighbors[0];
                const auto& b = neighbors[1];
                const float dot = static_cast<float>(a.first * b.first + a.second * b.second);
                const float lengths = std::sqrt(
                    static_cast<float>((a.first * a.first + a.second * a.second) *
                                       (b.first * b.first + b.second * b.second)));
                if (lengths > 0.0f && dot / lengths > -0.8f)
                    candidates[row][col] = 1;
            }
        }
    }

    return candidates;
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
    const std::unordered_map<std::size_t, std::vector<std::size_t>>& nodesByCell,
    const std::vector<std::vector<float>>& map,
    GridCell start,
    GridCell end,
    std::size_t from,
    std::size_t to)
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

            const auto nodeCell = nodesByCell.find(cellIndex(y, x, columns));
            if (nodeCell != nodesByCell.end())
            {
                for (std::size_t index : nodeCell->second)
                {
                    if (index != from && index != to)
                        return false;
                }
            }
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

NavigationGraph buildGraph(
    const std::vector<std::vector<float>>& map,
    const Position& robot,
    const GridInfo& grid)
{
    NavigationGraph graph;
    graph.nodes.push_back({robot.x, robot.y, GraphNodeType::Robot});

    if (map.empty() || map.front().empty() || grid.passo <= 0.0f)
        return graph;

    const auto frontierMask = detectFrontiers(map);
    for (const auto& cluster : collectComponents(frontierMask, 2))
        graph.nodes.push_back(nodeAtComponentCenter(cluster, grid, GraphNodeType::Frontier));

    const auto junctionMask = detectTurnsAndJunctions(map);
    for (const auto& cluster : collectComponents(junctionMask, 1))
    {
        GraphNode node = nodeAtComponentCenter(cluster, grid, GraphNodeType::Junction);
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
            existing->type = GraphNodeType::FrontierJunction;
    }

    const int rows = static_cast<int>(map.size());
    const int columns = static_cast<int>(map.front().size());
    std::vector<GridCell> nodeCells;
    nodeCells.reserve(graph.nodes.size());
    for (const GraphNode& node : graph.nodes)
    {
        GridCell cell{-1, -1};
        if (!worldToCell(node.x, node.y, grid, rows, columns, cell))
            cell = {-1, -1};
        nodeCells.push_back(cell);
    }

    std::unordered_map<std::size_t, std::vector<std::size_t>> nodesByCell;
    for (std::size_t index = 0; index < nodeCells.size(); ++index)
    {
        if (nodeCells[index].row >= 0)
        {
            nodesByCell[cellIndex(nodeCells[index].row, nodeCells[index].col, columns)]
                .push_back(index);
        }
    }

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

            if (hasClearLineOfSight(
                    nodesByCell, map,
                    nodeCells[from], nodeCells[to], from, to))
                graph.edges.push_back({from, to});
        }
    }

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

NavigationGraph getNavigationGraphSnapshot()
{
    std::lock_guard<std::mutex> lock(graphMutex);
    return navigationGraph;
}
