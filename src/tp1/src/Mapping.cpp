#include "Mapping.hpp"
#include "rclcpp/rclcpp.hpp"
#include "Globals.hpp"
#include "NavigationGraph.hpp"
#include "PerformanceLog.hpp"

#include <GLFW/glfw3.h>
#include <algorithm>
#include <vector>
#include <cmath>
#include <iostream>
#include <fstream>
#include <unistd.h>
#include <sstream>
#include <chrono>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>
#include <utility>


// Variável global ou extern para compartilhar posição do robô
extern Position roboPosicao;

std::vector<double> sensorAngles = {-90, -50, -30, -10, 10, 30, 50, 90, 90, 130, 150, 170, -170, -150, -130, -90};
//std::vector<float> offset = {0.8, 0.7};
std::vector<float> offset = {0.0, 0.0};
float scaleFactor = 0.03f;
constexpr int kDefaultMapCellSizeMillimeters = 150;

// Histórico de posições
std::vector<Position> caminho;

// Cria Grade e Matrizes
GridInfo grid = {
    -1.0f, 1.0f,
    kDefaultMapCellSizeMillimeters / 1000.0f * scaleFactor
};
int size = (grid.fim - grid.inicio) / grid.passo;  
// Bayes
// std::vector<std::vector<float>> matrizMundo(size, std::vector<float>(size, 0.5f));
// HIMM
std::vector<std::vector<float>> matrizMundo(size, std::vector<float>(size, 7.5f));
std::vector<std::vector<std::uint8_t>> matrizConhecida(
    size, std::vector<std::uint8_t>(size, 0));
std::vector<std::vector<int>> matrizPath(size, std::vector<int>(size, 0));

namespace
{
struct MappingLaserScan
{
    std::vector<float> ranges;
    float angleMin = 0.0f;
    float angleIncrement = 0.0f;
    float rangeMin = 0.0f;
    float rangeMax = 0.0f;
    std::uint64_t sourceTimestampNanoseconds = 0;
    std::uint64_t revision = 0;
};

std::mutex laserScanMutex;
MappingLaserScan latestLaserScan;
constexpr int kMinimumMapCellSizeMillimeters = 100;
constexpr int kMaximumMapCellSizeMillimeters = 500;
std::atomic<int> requestedMapCellSizeMillimeters{
    kDefaultMapCellSizeMillimeters};
std::atomic<bool> mapCellSizeLocked{false};
std::mutex occupancyMapMutex;
std::atomic<std::uint64_t> occupancyMapRevision{1};
std::atomic<std::uint64_t> graphInputRevision{1};

enum class GraphCellClass
{
    Free,
    Unknown,
    Occupied
};

GraphCellClass graphCellClass(
    float value,
    const CellClassificationThresholds& thresholds)
{
    if (!std::isfinite(value) || value >= thresholds.occupiedFrom)
        return GraphCellClass::Occupied;
    if (value < thresholds.freeBelow)
        return GraphCellClass::Free;
    return GraphCellClass::Unknown;
}

struct OccupancyMapDirtyBounds
{
    int minRow = std::numeric_limits<int>::max();
    int minColumn = std::numeric_limits<int>::max();
    int maxRow = -1;
    int maxColumn = -1;

    bool valid() const
    {
        return maxRow >= minRow && maxColumn >= minColumn;
    }

    void include(int row, int column)
    {
        minRow = std::min(minRow, row);
        minColumn = std::min(minColumn, column);
        maxRow = std::max(maxRow, row);
        maxColumn = std::max(maxColumn, column);
    }
};

OccupancyMapDirtyBounds occupancyMapDirtyBounds;
bool occupancyMapFullyDirty = false;

void markOccupancyMapCellDirty(int row, int column)
{
    occupancyMapDirtyBounds.include(row, column);
}

void markOccupancyMapFullyDirtyLocked()
{
    occupancyMapFullyDirty = true;
    occupancyMapDirtyBounds = {};
    if (!matrizMundo.empty() && !matrizMundo.front().empty())
    {
        occupancyMapDirtyBounds.include(0, 0);
        occupancyMapDirtyBounds.include(
            static_cast<int>(matrizMundo.size()) - 1,
            static_cast<int>(matrizMundo.front().size()) - 1);
    }
}

struct GraphUpdateRequest
{
    std::vector<std::vector<float>> occupancyMap;
    std::vector<std::vector<std::uint8_t>> knownMap;
    Position robotPosition{};
    GridInfo grid{};
    std::uint64_t inputRevision = 0;
};

class NavigationGraphWorker
{
public:
    ~NavigationGraphWorker()
    {
        stop();
    }

    bool start()
    {
        try
        {
            worker_ = std::thread(&NavigationGraphWorker::run, this);
            return true;
        }
        catch (const std::system_error& error)
        {
            std::cerr << "Nao foi possivel iniciar a thread do grafo: "
                      << error.what() << '\n';
            return false;
        }
    }

    void submit(GraphUpdateRequest request)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pendingRequest_ = std::move(request);
        }
        condition_.notify_one();
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
            pendingRequest_.reset();
        }
        condition_.notify_one();
        if (worker_.joinable())
            worker_.join();
    }

private:
    void run()
    {
        while (true)
        {
            GraphUpdateRequest request;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                condition_.wait(
                    lock, [this]
                    {
                        return stopping_ || pendingRequest_.has_value();
                    });
                if (stopping_)
                    return;
                request = std::move(*pendingRequest_);
                pendingRequest_.reset();
            }

            const auto graphBuildStart = std::chrono::steady_clock::now();
            updateNavigationGraph(
                request.occupancyMap, request.knownMap,
                request.robotPosition, request.grid,
                request.inputRevision);
            const auto graphBuildEnd = std::chrono::steady_clock::now();
            recordPerformanceSample(
                "mapping", "graph_rebuild_us",
                static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        graphBuildEnd - graphBuildStart).count()));
        }
    }

    std::mutex mutex_;
    std::condition_variable condition_;
    std::optional<GraphUpdateRequest> pendingRequest_;
    std::thread worker_;
    bool stopping_ = false;
};
}

void setLaserScanForMapping(
    const std::vector<float>& ranges,
    float angleMin,
    float angleIncrement,
    float rangeMin,
    float rangeMax,
    std::uint64_t timestampNanoseconds)
{
    std::lock_guard<std::mutex> lock(laserScanMutex);
    if (timestampNanoseconds != 0 &&
        latestLaserScan.sourceTimestampNanoseconds == timestampNanoseconds)
        return;
    latestLaserScan.ranges = ranges;
    latestLaserScan.angleMin = angleMin;
    latestLaserScan.angleIncrement = angleIncrement;
    latestLaserScan.rangeMin = rangeMin;
    latestLaserScan.rangeMax = rangeMax;
    latestLaserScan.sourceTimestampNanoseconds = timestampNanoseconds;
    ++latestLaserScan.revision;
}

int getMapCellSizeMillimeters()
{
    return requestedMapCellSizeMillimeters.load(std::memory_order_relaxed);
}

void setMapCellSizeMillimeters(int cellSizeMillimeters)
{
    if (mapCellSizeLocked.load(std::memory_order_relaxed))
        return;
    requestedMapCellSizeMillimeters.store(
        std::clamp(
            cellSizeMillimeters,
            kMinimumMapCellSizeMillimeters,
            kMaximumMapCellSizeMillimeters),
        std::memory_order_relaxed);
}

void lockMapCellSize()
{
    mapCellSizeLocked.store(true, std::memory_order_relaxed);
}

bool isMapCellSizeLocked()
{
    return mapCellSizeLocked.load(std::memory_order_relaxed);
}

std::mutex& getOccupancyMapMutex()
{
    return occupancyMapMutex;
}

std::uint64_t getOccupancyMapRevision()
{
    return occupancyMapRevision.load(std::memory_order_acquire);
}

std::uint64_t getGraphInputRevision()
{
    return graphInputRevision.load(std::memory_order_acquire);
}

OccupancyMapSnapshot getOccupancyMapSnapshot()
{
    std::lock_guard<std::mutex> lock(occupancyMapMutex);
    return {matrizMundo, grid,
            occupancyMapRevision.load(std::memory_order_relaxed)};
}

OccupancyMapRegionSnapshot getOccupancyMapRegionSnapshot(
    std::uint64_t lastRevision,
    int cachedRows,
    int cachedColumns)
{
    std::lock_guard<std::mutex> lock(occupancyMapMutex);
    OccupancyMapRegionSnapshot snapshot;
    snapshot.grid = grid;
    snapshot.revision =
        occupancyMapRevision.load(std::memory_order_relaxed);
    snapshot.mapRows = static_cast<int>(matrizMundo.size());
    snapshot.mapColumns =
        matrizMundo.empty() ? 0 : static_cast<int>(matrizMundo.front().size());

    snapshot.fullMap =
        lastRevision == 0 ||
        cachedRows != snapshot.mapRows ||
        cachedColumns != snapshot.mapColumns ||
        occupancyMapFullyDirty;

    OccupancyMapDirtyBounds bounds = occupancyMapDirtyBounds;
    if (snapshot.fullMap && snapshot.mapRows > 0 && snapshot.mapColumns > 0)
    {
        bounds = {};
        bounds.include(0, 0);
        bounds.include(snapshot.mapRows - 1, snapshot.mapColumns - 1);
    }

    if (bounds.valid())
    {
        snapshot.rowOffset = bounds.minRow;
        snapshot.columnOffset = bounds.minColumn;
        snapshot.rows = bounds.maxRow - bounds.minRow + 1;
        snapshot.columns = bounds.maxColumn - bounds.minColumn + 1;
        snapshot.values.reserve(
            static_cast<std::size_t>(snapshot.rows) * snapshot.columns);
        for (int row = bounds.minRow; row <= bounds.maxRow; ++row)
        {
            const auto first = matrizMundo[row].begin() + bounds.minColumn;
            const auto last = matrizMundo[row].begin() + bounds.maxColumn + 1;
            snapshot.values.insert(snapshot.values.end(), first, last);
        }
        snapshot.hasChanges = true;
    }

    occupancyMapDirtyBounds = {};
    occupancyMapFullyDirty = false;
    return snapshot;
}

void markOccupancyMapFullyDirty()
{
    std::lock_guard<std::mutex> lock(occupancyMapMutex);
    markOccupancyMapFullyDirtyLocked();
    occupancyMapRevision.fetch_add(1, std::memory_order_release);
    graphInputRevision.fetch_add(1, std::memory_order_release);
}

namespace
{
MappingLaserScan getLaserScanSnapshot()
{
    std::lock_guard<std::mutex> lock(laserScanMutex);
    return latestLaserScan;
}
}


float round2(float valor) {
    return std::round(valor * 100.0f) / 100.0f;
}

void salvaMatriz(const std::vector<std::vector<float>>& matriz, const std::string& nomeArquivo) {
    std::ofstream arquivo(nomeArquivo);

    if (!arquivo.is_open()) {
        std::cerr << "Erro ao abrir o arquivo " << nomeArquivo << " para escrita." << std::endl;
        return;
    }

    for (const auto& linha : matriz) {
        for (const auto& valor : linha) {
            arquivo << valor << " ";
        }
        arquivo << "\n";
    }

    arquivo.close();
    std::cout << "Matriz salva com sucesso em " << nomeArquivo << std::endl;
}

std::vector<std::vector<float>> loadMatrix(const std::string& nomeArquivo) {
    std::ifstream arquivo(nomeArquivo);
    std::vector<std::vector<float>> matriz;

    if (!arquivo.is_open()) {
        std::cerr << "Erro ao abrir o arquivo " << nomeArquivo << " para leitura." << std::endl;
        return matriz;
    }

    std::string linha;
    while (std::getline(arquivo, linha)) {
        std::istringstream stream(linha);
        std::vector<float> linhaMatriz;
        float valor;

        while (stream >> valor) {
            linhaMatriz.push_back(valor);
        }

        if (!linhaMatriz.empty()) {
            matriz.push_back(linhaMatriz);
        }
    }

    arquivo.close();
    std::cout << "Matriz carregada com sucesso de " << nomeArquivo << std::endl;
    return matriz;
}

MatrixPosition findCell(float x, float y, float inicio, float passo) {
    int coluna = static_cast<int>((x - inicio) / passo);
    int linha  = static_cast<int>((y - inicio) / passo);

    return {linha, coluna};
} // Conversão de ponto para célula da matriz

CellCenter centroDaCelula(const MatrixPosition& pos, float inicio, float passo) {
    float x = inicio + pos.coluna * passo + passo / 2.0f;
    float y = inicio + pos.linha  * passo + passo / 2.0f;
    return {x, y};
} // Ponto central da célula

CellRelativeInfo calculaDistanciaEAngulo(const CellCenter& centroRobo,const CellCenter& centroPonto,float yawRobo) {
    float dx = centroPonto.x - centroRobo.x;
    float dy = centroPonto.y - centroRobo.y;

    float distancia = std::sqrt(dx * dx + dy * dy);
    float anguloAbsoluto = std::atan2(dy, dx);

    // Normaliza para [0, 2PI)
    if(anguloAbsoluto < 0){
        anguloAbsoluto += 2 * M_PI;
    }

    float yawRad = yawRobo;
    if (yawRad < 0) yawRad += 2 * M_PI;

    float anguloRelativo = anguloAbsoluto - yawRad;

    // Normaliza para [-PI, PI]
    if (anguloRelativo > M_PI) anguloRelativo -= 2 * M_PI;
    if (anguloRelativo < -M_PI) anguloRelativo += 2 * M_PI;

    // Converte para graus
    float anguloRelativoGraus = anguloRelativo * 180.0f / M_PI;

    return {distancia, anguloRelativoGraus};
} // Distancia e angulo entre dois pontos (centro de celulas)

bool posicaoValida(const MatrixPosition& pos, int linhas, int colunas) {
    return (pos.linha >= 0 && pos.linha < linhas &&
            pos.coluna >= 0 && pos.coluna < colunas);
} // Verifica se a posição faz parte da matriz 

float bayes(float R, float r, float s, float beta, float alpha, float max, float pOcup) {

    float rangeDetect = 0.01f;
    float pOcupS = 0.5f;

    if ((r >= s - rangeDetect) && (r <= s + rangeDetect) && (s <= R)){
        float pSOcup = 0.5f * ( (R-r)/R + (beta-std::abs(alpha))/beta ) * max;
        float pSVaz = 1.0f - pSOcup;
        float pSOcup_pOcup = pSOcup * pOcup;
        float pSVaz_pVaz = pSVaz * ( 1 - pOcup );
        pOcupS = (pSOcup_pOcup / (pSOcup_pOcup + pSVaz_pVaz));
    }
    else{
        float pVaz = 1 - pOcup;
        float pSVaz = 0.5f * ( (R-r)/R + (beta-std::abs(alpha))/beta ) * max;
        float pSOcup = 1.0f - pSVaz;
        float pSVaz_pVaz = pSVaz * pVaz;
        float pSOcup_pOcup = pSOcup * pOcup;

        pOcupS = (pSOcup_pOcup / (pSOcup_pOcup + pSVaz_pVaz));
    }

    // Debug 
    /*if (false){
        std::cout 
            << "pSOcup: " << pSOcup << " "
            << "pSVaz: " << pSVaz << " "
            << "pOcup: " << pOcup << " "
            << "pSOcup_pOcup: " << pSOcup_pOcup << " "
            << "pSVaz_pVaz: " << pSVaz_pVaz << " "
            << "pOcupS: " << pOcupS << " "
        << std::endl;
    }*/

    return pOcupS;

} // Calculo da probabilidade de ocupação por bayes

void atualizaMatrizBayes(std::vector<std::vector<float>>& matriz, Robot robot, float sensorAngle) {
    int linhas = matriz.size();
    int colunas = matriz[0].size();

    for (int i = 0; i < linhas; ++i) {
        for (int j = 0; j < colunas; ++j) {
            
            MatrixPosition posAtual = {i, j};
            CellCenter centroAtual = centroDaCelula(posAtual, grid.inicio, grid.passo);

            // Calcula ângulo relativo e distância entre célula e centro do robô
            CellRelativeInfo relations = calculaDistanciaEAngulo(
                robot.cellCenter, 
                centroAtual, 
                robot.pos.theta - sensorAngle // yaw do robô + ângulo do sensor
            );

            float r = relations.distancia; // em relação ao mapa
            float alpha = relations.anguloRelativo; // em relação ao mapa
            float beta = robot.beta;
            float delta = 0.01f;
            float R = 2.0f; // alcance máximo do sensor que considero válido

            // Está no cone do sensor?
            if (r <= R * scaleFactor && (r <= robot.s + delta) && alpha >= -beta && alpha <= beta) {
                float pOcup_atual = matriz[i][j];
                float pOcup = bayes(R, r, robot.s, beta, alpha, 0.98f, pOcup_atual);
                matriz[i][j] = pOcup;
            }
        }
    }

    //salvaMatriz(matriz, "matriz.txt");
} // Método de atualização das células da matriz para ocupação

std::vector<MatrixPosition> bresenham(MatrixPosition start, MatrixPosition end) {
    std::vector<MatrixPosition> points;

    int x0 = start.coluna;
    int y0 = start.linha;
    int x1 = end.coluna;
    int y1 = end.linha;

    int dx = abs(x1 - x0);
    int dy = -abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    while (true) {
        points.push_back({y0, x0});

        if (x0 == x1 && y0 == y1) break;

        int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }

    return points;
}

static bool atualizaMatrizHIMM(
    std::vector<std::vector<float>>& matriz,
    std::vector<std::vector<std::uint8_t>>& knownMap,
    const Robot& robot,
    float sensorAngle,
    const CellClassificationThresholds& thresholds,
    bool& graphRelevantChanged,
    float maxRange = 2.0f,
    float incremento = 3.0f,
    float decremento = 1.0f,
    float minValor = 0.0f,
    float maxValor = 15.0f
) {
    bool changed = false;

    // Calcula a posição final do feixe do sensor
    float anguloGlobal = robot.pos.theta - sensorAngle;
    bool noDetect = false;

    float distanciaSensor = robot.s;
    if (distanciaSensor > maxRange*scaleFactor) {
        distanciaSensor = maxRange*scaleFactor;
        noDetect = true;
    }

    float xFinal = robot.cellCenter.x + cos(anguloGlobal) * distanciaSensor;
    float yFinal = robot.cellCenter.y + sin(anguloGlobal) * distanciaSensor;

    // Converte posições reais em posições de célula
    MatrixPosition celulaInicial = robot.gridPos;
    MatrixPosition celulaFinal = findCell(xFinal, yFinal, grid.inicio, grid.passo);
    if (!posicaoValida(celulaFinal, matriz.size(), matriz[0].size()))
        return false;

    // Algoritmo de Bresenham para traçar o feixe entre celulaInicial e celulaFinal
    std::vector<MatrixPosition> caminho = bresenham(celulaInicial, celulaFinal);

    // Marca as células atravessadas como livres
    for (size_t i = 0; i + 1 < caminho.size(); ++i) { // exceto a última
        float& cell = matriz[caminho[i].linha][caminho[i].coluna];
        const float previousCell = cell;
        const std::uint8_t previousKnown =
            knownMap[caminho[i].linha][caminho[i].coluna];
        cell = std::max(minValor, cell - decremento);
        knownMap[caminho[i].linha][caminho[i].coluna] = 1;
        if (cell != previousCell)
        {
            markOccupancyMapCellDirty(
                caminho[i].linha, caminho[i].coluna);
            graphRelevantChanged =
                graphRelevantChanged ||
                graphCellClass(previousCell, thresholds) !=
                    graphCellClass(cell, thresholds);
            changed = true;
        }
        if (previousKnown != 1)
        {
            graphRelevantChanged = true;
            changed = true;
        }
    }

    // Marca a última célula (possível obstáculo) como ocupada
    if (!caminho.empty()) {
        MatrixPosition ocupada = caminho.back();
        const std::uint8_t previousKnown =
            knownMap[ocupada.linha][ocupada.coluna];
        knownMap[ocupada.linha][ocupada.coluna] = 1;
        float& cellCentral = matriz[ocupada.linha][ocupada.coluna];
        const float previousCell = cellCentral;

        if (!noDetect) {
            float soma = 0.0f;
            float pesos[3][3] = {
                {0.5f, 0.5f, 0.5f},
                {0.5f, 1.0f, 0.5f},
                {0.5f, 0.5f, 0.5f}
            };

            for (int i = -1; i <= 1; ++i) {
                for (int j = -1; j <= 1; ++j) {
                    int linhaVizinha = ocupada.linha + i;
                    int colunaVizinha = ocupada.coluna + j;

                    if (posicaoValida({linhaVizinha, colunaVizinha}, matriz.size(), matriz[0].size())) {
                        float peso = pesos[i + 1][j + 1];

                        if (i == 0 && j == 0) {
                            soma += incremento * peso;  // centro usa o incremento
                        } else {
                            soma += matriz[linhaVizinha][colunaVizinha] * peso; // vizinhos usam valor atual
                        }
                    }
                }
            }

            cellCentral = std::min(maxValor, soma);
        } else {
            cellCentral = std::max(minValor, cellCentral - decremento);
        }
        if (cellCentral != previousCell)
        {
            markOccupancyMapCellDirty(ocupada.linha, ocupada.coluna);
            graphRelevantChanged =
                graphRelevantChanged ||
                graphCellClass(previousCell, thresholds) !=
                    graphCellClass(cellCentral, thresholds);
            changed = true;
        }
        if (previousKnown != 1)
        {
            graphRelevantChanged = true;
            changed = true;
        }

    }
    return changed;
}// Método de atualização das células da matriz para ocupação


void* mappingThreadFunction(void* arg) {
    NavigationGraphWorker graphWorker;
    const bool graphWorkerStarted = graphWorker.start();
    std::uint64_t processedMapUpdates = 0;
    auto nextGraphUpdate = std::chrono::steady_clock::now();
    std::uint64_t lastGraphInputRevision = 0;
    MatrixPosition lastGraphRobotCell{-1, -1};
    std::size_t lastFrontierClusterSize = getMinimumFrontierClusterSize();
    int lastMinimumPassageCells = getMinimumPassageCells();
    int lastConnectorMergeDistanceCells =
        getConnectorMergeDistanceCells();
    CellClassificationThresholds lastThresholds =
        getCellClassificationThresholds();
    int appliedMapCellSizeMillimeters = kDefaultMapCellSizeMillimeters;
    std::uint64_t lastProcessedLaserScan = 0;

    while (rclcpp::ok()) {
        bool mapWasReset = false;
        const int requestedCellSizeMillimeters =
            getMapCellSizeMillimeters();
        if (requestedCellSizeMillimeters != appliedMapCellSizeMillimeters) {
            std::lock_guard<std::mutex> mapLock(occupancyMapMutex);
            grid.passo =
                requestedCellSizeMillimeters / 1000.0f * scaleFactor;
            size = static_cast<int>(
                (grid.fim - grid.inicio) / grid.passo);
            matrizMundo.assign(
                size, std::vector<float>(size, 7.5f));
            matrizConhecida.assign(
                size, std::vector<std::uint8_t>(size, 0));
            matrizPath.assign(
                size, std::vector<int>(size, 0));
            markOccupancyMapFullyDirtyLocked();
            occupancyMapRevision.fetch_add(1, std::memory_order_release);
            graphInputRevision.fetch_add(1, std::memory_order_release);
            appliedMapCellSizeMillimeters =
                requestedCellSizeMillimeters;
            lastProcessedLaserScan = 0;
            mapWasReset = true;
        }

        std::vector<std::vector<float>> graphMapSnapshot;
        std::vector<std::vector<std::uint8_t>> graphKnownSnapshot;
        Position graphRobotPosition{};
        GridInfo graphGridSnapshot{};
        bool rebuildGraph = false;
        std::uint64_t mapUpdateDurationMicroseconds = 0;
        bool logMapUpdateDuration = false;
        std::uint64_t graphInputCopyDurationMicroseconds = 0;
        std::unique_lock<std::mutex> mapLock(occupancyMapMutex);
        MatrixPosition matPosRobo = findCell(roboPosicao.x * scaleFactor - offset[0], 
                                              roboPosicao.y * scaleFactor - offset[1], 
                                              grid.inicio, grid.passo);
        
        int linhas = matrizMundo.size();
        int colunas = matrizMundo[0].size();

        const MappingLaserScan laserScan = getLaserScanSnapshot();
        if (posicaoValida(matPosRobo, linhas, colunas) &&
            !laserScan.ranges.empty() &&
            laserScan.revision != lastProcessedLaserScan &&
            laserScan.angleIncrement > 0.0f)
        {
            const auto mapUpdateStart = std::chrono::steady_clock::now();
            lastProcessedLaserScan = laserScan.revision;
            CellCenter centroCelRobo = centroDaCelula(matPosRobo, grid.inicio, grid.passo);
            Robot robotInfo = {matPosRobo, roboPosicao, centroCelRobo, 0.0f};
            const float maxRange =
                laserScan.rangeMax > 0.0f
                    ? std::min(kLaserMaxRangeMeters, laserScan.rangeMax)
                    : kLaserMaxRangeMeters;
            const CellClassificationThresholds mappingThresholds =
                getCellClassificationThresholds();
            bool mapChanged = false;
            bool graphRelevantChanged = false;
            for (std::size_t index = 0;
                 index < laserScan.ranges.size(); ++index)
            {
                const float relativeAngle =
                    laserScan.angleMin +
                    static_cast<float>(index) * laserScan.angleIncrement;
                if (relativeAngle < -static_cast<float>(M_PI_2) ||
                    relativeAngle > static_cast<float>(M_PI_2))
                    continue;

                float range = laserScan.ranges[index];
                if (std::isnan(range))
                    continue;
                if (range < 0.0f || !std::isfinite(range) ||
                    range >= maxRange)
                {
                    range = maxRange + 0.01f;
                }
                else if (range < laserScan.rangeMin)
                {
                    continue;
                }

                robotInfo.s = range * scaleFactor;
                mapChanged = atualizaMatrizHIMM(
                    matrizMundo, matrizConhecida, robotInfo,
                    -relativeAngle, mappingThresholds,
                    graphRelevantChanged, maxRange) || mapChanged;
            }
            if (mapChanged)
                occupancyMapRevision.fetch_add(1, std::memory_order_release);
            if (graphRelevantChanged)
                graphInputRevision.fetch_add(1, std::memory_order_release);
            if (++processedMapUpdates % 30 == 0)
            {
                const auto mapUpdateEnd = std::chrono::steady_clock::now();
                mapUpdateDurationMicroseconds =
                    static_cast<std::uint64_t>(
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            mapUpdateEnd - mapUpdateStart).count());
                logMapUpdateDuration = true;
            }
        }

        const std::size_t currentFrontierClusterSize =
            getMinimumFrontierClusterSize();
        const int currentMinimumPassageCells = getMinimumPassageCells();
        const int currentConnectorMergeDistanceCells =
            getConnectorMergeDistanceCells();
        const CellClassificationThresholds currentThresholds =
            getCellClassificationThresholds();
        const bool thresholdsChanged =
            currentThresholds.freeBelow != lastThresholds.freeBelow ||
            currentThresholds.occupiedFrom != lastThresholds.occupiedFrom;
        std::uint64_t currentGraphInputRevision =
            graphInputRevision.load(std::memory_order_relaxed);
        const bool robotMovedToAnotherCell =
            matPosRobo.linha != lastGraphRobotCell.linha ||
            matPosRobo.coluna != lastGraphRobotCell.coluna;
        const bool graphConfigurationChanged =
            mapWasReset ||
            currentFrontierClusterSize != lastFrontierClusterSize ||
            currentMinimumPassageCells != lastMinimumPassageCells ||
            currentConnectorMergeDistanceCells !=
                lastConnectorMergeDistanceCells ||
            thresholdsChanged;
        if (graphConfigurationChanged)
        {
            currentGraphInputRevision =
                graphInputRevision.fetch_add(
                    1, std::memory_order_release) + 1;
        }
        const bool graphInputsChanged =
            currentGraphInputRevision != lastGraphInputRevision ||
            robotMovedToAnotherCell;
        const auto now = std::chrono::steady_clock::now();
        if (graphConfigurationChanged ||
            (graphInputsChanged && now >= nextGraphUpdate)) {
            if (robotMovedToAnotherCell &&
                currentGraphInputRevision == lastGraphInputRevision)
            {
                currentGraphInputRevision =
                    graphInputRevision.fetch_add(
                        1, std::memory_order_release) + 1;
            }
            graphRobotPosition = {
                roboPosicao.x * scaleFactor - offset[0],
                roboPosicao.y * scaleFactor - offset[1],
                roboPosicao.theta
            };
            const auto mapSnapshotStart = std::chrono::steady_clock::now();
            graphMapSnapshot = matrizMundo;
            graphKnownSnapshot = matrizConhecida;
            graphGridSnapshot = grid;
            lastGraphInputRevision = currentGraphInputRevision;
            lastGraphRobotCell = matPosRobo;
            const auto mapSnapshotEnd = std::chrono::steady_clock::now();
            graphInputCopyDurationMicroseconds =
                static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        mapSnapshotEnd - mapSnapshotStart).count());
            lastFrontierClusterSize = currentFrontierClusterSize;
            lastMinimumPassageCells = currentMinimumPassageCells;
            lastConnectorMergeDistanceCells =
                currentConnectorMergeDistanceCells;
            lastThresholds = currentThresholds;
            nextGraphUpdate = now + std::chrono::milliseconds(500);
            rebuildGraph = true;
        }
        mapLock.unlock();

        if (logMapUpdateDuration)
            recordPerformanceSample(
                "mapping", "laser_map_update_us",
                mapUpdateDurationMicroseconds);
        if (rebuildGraph)
            recordPerformanceSample(
                "mapping", "graph_input_copy_us",
                graphInputCopyDurationMicroseconds);

        if (rebuildGraph)
        {
            GraphUpdateRequest request{
                std::move(graphMapSnapshot),
                std::move(graphKnownSnapshot),
                graphRobotPosition,
                graphGridSnapshot,
                currentGraphInputRevision};
            if (graphWorkerStarted)
            {
                graphWorker.submit(std::move(request));
            }
            else
            {
                const auto graphBuildStart =
                    std::chrono::steady_clock::now();
                updateNavigationGraph(
                    request.occupancyMap, request.knownMap,
                    request.robotPosition, request.grid,
                    request.inputRevision);
                const auto graphBuildEnd =
                    std::chrono::steady_clock::now();
                recordPerformanceSample(
                    "mapping", "graph_rebuild_us",
                    static_cast<std::uint64_t>(
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            graphBuildEnd - graphBuildStart).count()));
            }
        }

        // Pequena pausa para não sobrecarregar a CPU
        usleep(10000); // 10ms
    }

    return NULL;
}