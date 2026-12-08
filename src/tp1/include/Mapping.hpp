// mapping.hpp
#ifndef MAPPING_HPP
#define MAPPING_HPP

#include <cmath>
#include <cstdint>
#include <mutex>
#include <vector>
#include <string>

extern std::vector<std::vector<std::uint8_t>> matrizConhecida;

void* mappingThreadFunction(void* arg);
void setLaserScanForMapping(
    const std::vector<float>& ranges,
    float angleMin,
    float angleIncrement,
    float rangeMin,
    float rangeMax,
    std::uint64_t timestampNanoseconds);
int getMapCellSizeMillimeters();
void setMapCellSizeMillimeters(int cellSizeMillimeters);
void lockMapCellSize();
bool isMapCellSizeLocked();
std::mutex& getOccupancyMapMutex();
std::uint64_t getOccupancyMapRevision();
std::uint64_t getGraphInputRevision();

struct Position {
    float x, y, theta;
    bool isEqual(const Position& other, float epsilon = 1e-4f) const {
        return std::abs(x - other.x) < epsilon && std::abs(y - other.y) < epsilon;
    }
};

struct GridInfo {
    float inicio;
    float fim;
    float passo;
};

struct OccupancyMapSnapshot
{
    std::vector<std::vector<float>> values;
    GridInfo grid;
    std::uint64_t revision;
};

OccupancyMapSnapshot getOccupancyMapSnapshot();

struct OccupancyMapRegionSnapshot
{
    std::vector<float> values;
    GridInfo grid{};
    std::uint64_t revision = 0;
    int mapRows = 0;
    int mapColumns = 0;
    int rowOffset = 0;
    int columnOffset = 0;
    int rows = 0;
    int columns = 0;
    bool hasChanges = false;
    bool fullMap = false;
};

OccupancyMapRegionSnapshot getOccupancyMapRegionSnapshot(
    std::uint64_t lastRevision,
    int cachedRows,
    int cachedColumns);
void markOccupancyMapFullyDirty();

inline constexpr float kLaserMaxRangeMeters = 2.0f;

struct MatrixPosition {
    int linha;
    int coluna;
};

struct CellCenter {
    float x;
    float y;
};

struct Robot {
    MatrixPosition gridPos;
    Position pos;
    CellCenter cellCenter;
    double s;
    float beta = 10.0f; 
};

struct CellRelativeInfo {
    float distancia;
    float anguloRelativo; // em radianos
};

struct CellInfo {
    MatrixPosition celula;
    CellCenter centro;
    CellRelativeInfo relations;
};

float round2(float valor);
float bayes(float R, float r, float s, float beta, float alpha, float max, float pOcup);
int himm();

void atualizaMatrizHIMM(
    std::vector<std::vector<int>>& matriz,
    const Robot& robot,
    float sensorAngle,
    float maxRange = 2.0f,
    int incremento = 3,
    int decremento = 1,
    int minValor = 0,
    int maxValor = 15
);
void atualizaMatrizBayes(std::vector<std::vector<float>>& matriz, Robot robot, float sensorAngle);
void salvaMatriz(const std::vector<std::vector<float>>& matriz, const std::string& nomeArquivo);
std::vector<std::vector<float>> loadMatrix(const std::string& nomeArquivo);

bool posicaoValida(const MatrixPosition& pos, int linhas, int colunas);

MatrixPosition findCell(float x, float y, float inicio, float passo);

CellCenter centroDaCelula(const MatrixPosition& pos, float inicio, float passo);

CellRelativeInfo calculaDistanciaEAngulo(const CellCenter& centroRobo,const CellCenter& centroPonto,float yawRobo);


#endif // MAPPING_HPP
