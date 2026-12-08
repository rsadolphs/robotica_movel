#include "Action.h"
#include "Utils.h"
#include "Mapping.hpp"

#include <algorithm>
#include <vector>
#include <cstddef>
#include <iostream>
#include <limits>
#include <cmath>
#include <tuple>
#include <array>
#include <utility>
#include <fstream>

extern std::vector<std::vector<float>> matrizMundo;  // mapping.cpp

Position roboPosicao = {0.0f, 0.0f, 0.0f}; 
MovingDirection side;

int firstMinDistPos = 0;
bool firstInfo = false;
std::vector<Position> positionArray;
std::vector<float> sonares;

extern std::vector<double> sensorAngles;

std::vector<std::vector<int>> senseWalls(const std::vector<float>& sonars) { 

    std::vector<std::vector<int>> knownSpace(100, std::vector<int>(100, 0));
    std::vector<std::tuple<int, int>> capturedPoints;
    const std::size_t sensorCount = std::min(sonars.size(), sensorAngles.size());
    if (sensorCount < 3) return knownSpace;

    for (std::size_t i = 0; i < sensorCount; ++i) {

        float reading = sonars[i] * 10.0;
        float angleRad = sensorAngles[i] * M_PI / 180.0;

        int dx = static_cast<int>(std::round(reading * std::cos(angleRad)));
        int dy = static_cast<int>(std::round(reading * std::sin(angleRad)));

        int x = 50 + dx;
        int y = 50 + dy;

        if (x<0){x=0;}
        if (y<0){y=0;}

        std::cout << "COORD " << i << ": (" << x << "," << y << ")" << std::endl;
        capturedPoints.emplace_back(x, y);

        if (x >= 0 && x < 100 && y >= 0 && y < 100) {
            knownSpace[x][y] = 1;
        }
    } 
    
    for (std::size_t i = 0; i < capturedPoints.size(); ++i) {
        const std::size_t a = (i + 1) % capturedPoints.size();
        const std::size_t b = (i + 2) % capturedPoints.size();

        std::array<std::array<int, 3>, 3> mat = {{
            {std::get<0>(capturedPoints[i]), std::get<1>(capturedPoints[i]), 1},
            {std::get<0>(capturedPoints[a]), std::get<1>(capturedPoints[a]), 1},
            {std::get<0>(capturedPoints[b]), std::get<1>(capturedPoints[b]), 1}
        }};

        int det = mat[0][0]*(mat[1][1]*mat[2][2] - mat[1][2]*mat[2][1])
            - mat[0][1]*(mat[1][0]*mat[2][2] - mat[1][2]*mat[2][0])
            + mat[0][2]*(mat[1][0]*mat[2][1] - mat[1][1]*mat[2][0]);

        
        std::cout << "Det (" << i << "," << a << "," << b << ") : " << det << std::endl;

    }

    return knownSpace;
}

std::pair<int, float> findMinPosition(const std::vector<float>& vec) {
    // Verifica se o vetor está vazio
    if (vec.empty()) {
        std::cerr << "O vetor está vazio!" << std::endl;
        return {-1, 0.0f};  // Retorna posição inválida e valor 0 se vetor vazio
    }

    int minPosition = 0;  // Inicializa a posição com o primeiro índice
    float minValue = vec[0];  // Inicializa o menor valor com o primeiro elemento

    // Percorre o vetor
    for (size_t i = 1; i < vec.size(); ++i) {
        if (vec[i] < minValue) {
            minValue = vec[i];  // Atualiza o menor valor
            minPosition = i;    // Atualiza a posição do menor valor
        }
    }

    return {minPosition, minValue};  // Retorna a posição e o valor do menor elemento
}

Action::Action()
{
    linVel = 0.0;
    angVel = 0.0;
}

void Action::avoidObstacles(std::vector<float> lasers, std::vector<float> sonars, std::vector<float> pose)
{
    if (pose.size() < 3 || sonars.size() < 8) {
        linVel = 0.0f;
        angVel = 0.0f;
        return;
    }

    roboPosicao = {pose[0], pose[1], pose[2]};
    sonares = sonars;
    positionArray.push_back(roboPosicao);

    auto [minPos, minDist] = findMinPosition(sonars);  // retorna o sensor com menor distancia e o valor.

    if (minPos>=0 && minPos <=7 && minDist <= 1){
        if (minPos <= 3){
            linVel= 0.0; angVel=-1.0; // rotação em sentido horário
        }
        else{
            linVel= 0.0; angVel=1.0; // rotação em sentido anti horário
        }
    }
    else{
        linVel= 3.0; angVel= 0.0; // movimenta pra frente
    }


}

void Action::keepAsFarthestAsPossibleFromWalls(std::vector<float> lasers, std::vector<float> sonars)
{
    // TODO: COMPLETAR FUNCAO
    /*
    float minDistance = 0.0f;
    int minDistPos = 0;

    auto [minPos, minDist] = findMinPosition(sonars); 


    if (minPos > 7 && minDist >= 1){
        if (sonars[0] < sonars[7]){
            linVel=1.0; angVel=-0.5;
        }
        else{
            if (sonars[7] < sonars[0]){
                linVel=1.0; angVel=0.5;
            }
            else{
                linVel=1.0; angVel=0.0;
            }
        }
    }
    else{
        if (minPos <= 3){
            linVel= 0.0; angVel=-1.0; // rotação em sentido horário
        }
        else{
            linVel= 0.0; angVel=1.0; // rotação em sentido anti horário
        }
        
    }
    */

    auto matrix = senseWalls(sonars);

}

float distPontos(Position p1, Position p2){
    return std::sqrt((p2.x - p1.x) * (p2.x - p1.x) + (p2.y - p1.y) * (p2.y - p1.y));
}

Position detectarParede(const std::vector<float>& pose, float distancia_sonar, bool esquerda) {
    float angulo = pose[2];

    float paredeX = pose[0];
    float paredeY = pose[1];

    float sinAng = sin(angulo);
    float cosAng = cos(angulo);

    if (esquerda){
        paredeX -=  distancia_sonar * sinAng;
        paredeY +=  distancia_sonar * cosAng;
    } else{
        paredeX +=  distancia_sonar * sinAng;
        paredeY -=  distancia_sonar * cosAng;        
    }

    Position pontoParede = {paredeX, paredeY};
    return {pontoParede};  
}

bool estaTrancado(const std::vector<Position>& posicoes, int ultimos = 10) {
    if (posicoes.size() < ultimos) return false;

    const Position& ref = posicoes[posicoes.size() - ultimos];
    for (size_t i = posicoes.size() - ultimos + 1; i < posicoes.size(); ++i) {
        if (!posicoes[i].isEqual(ref)) {
            return false;
        }
    }
    return true;
}

void Action::followTheWalls(std::vector<float> lasers, std::vector<float> sonars, std::vector<float> pose)
{
    if (pose.size() < 3 || sonars.size() < 5) {
        linVel = 0.0f;
        angVel = 0.0f;
        return;
    }

    auto [minPos, minDist] = findMinPosition(sonars);
    roboPosicao = {pose[0], pose[1], pose[2]};
    sonares = sonars;

    positionArray.push_back(roboPosicao);

    if (!firstInfo){
        firstMinDistPos = minPos;
        // verifica qual lado está mais próximo de uma parede
        if (firstMinDistPos >= 12 || firstMinDistPos <= 3){ 
            side = LEFT;
        }else{
            side = RIGHT;
        }
        firstInfo = true;
    }

    if (side == LEFT){
        // Parede mais proxima a frente pela esquerda
        if (minPos>0 && minPos<5){
            linVel=0.0; angVel=-0.2; // gira H
        }else 
            // Parede mais proxima atrás pela esquerda
            if (minPos>10){
                linVel=0.0; angVel=0.2; // gira AH
            }
        // Apenas quando a menor posição for 0 >> Alinhamento com a parede
        else{
            linVel=0.25; angVel=0.0; // anda reto

            if(sonars[0]<0.7){
                angVel=-0.2; // gira H
            }else
                if(sonars[0]>0.9){
                    angVel=0.2; // gira AH
                }
            //if (sonars[0]!=0.8){
            //    angVel = 2*(sonars[0]-0.8);
            //}
        }

        std::cout << sonars[0] << std::endl;
        // Anti colisão frontal
        if (sonars[3] <= 1.1 || sonars[4] <= 1.1){
            linVel= 0.0; angVel=-0.5; // rotação em sentido horário
        }
    }


    if (estaTrancado(positionArray)) {
        std::cout << "O robô está trancado!\n";
        linVel= 0.1;
    }
}

void Action::manualRobotMotion(MovingDirection direction, std::vector<float> sonars, std::vector<float> pose)
{
    if (pose.size() < 3 || sonars.size() < 5) {
        linVel = 0.0f;
        angVel = 0.0f;
        return;
    }

    roboPosicao = {pose[0], pose[1], pose[2]};
    sonares = sonars;
    positionArray.push_back(roboPosicao);

    if(direction == FRONT){
        linVel= 0.5; angVel= 0.0;
    }else if(direction == BACK){
        linVel=-0.5; angVel= 0.0;
    }else if(direction == LEFT){
        linVel= 0.0; angVel= 0.5;
    }else if(direction == RIGHT){
        linVel= 0.0; angVel=-0.5;
    }else if(direction == STOP){
        linVel= 0.0; angVel= 0.0;
    }
    
    if (sonars[3] <= 1.1 || sonars[4] <= 1.1){
        linVel= 0.0; 
    }
}

void Action::correctVelocitiesIfInvalid()
{
    float b=0.38;

    float leftVel  = linVel - angVel*b/(2.0);
    float rightVel = linVel + angVel*b/(2.0);

    float VELMAX = 0.5;

    float absLeft = fabs(leftVel);
    float absRight = fabs(rightVel);

    if(absLeft>absRight){
        if(absLeft > VELMAX){
            leftVel *= VELMAX/absLeft;
            rightVel *= VELMAX/absLeft;
        }
    }else{
        if(absRight > VELMAX){
            leftVel *= VELMAX/absRight;
            rightVel *= VELMAX/absRight;
        }
    }
    
    linVel = (leftVel + rightVel)/2.0;
    angVel = (rightVel - leftVel)/b;
}

float Action::getLinearVelocity()
{
    return linVel;
}

float Action::getAngularVelocity()
{
    return angVel;
}

bool salvouMapa = false;
bool carregouMapa = false;
MotionControl Action::handlePressedKey(char key)
{
    MotionControl mc{MANUAL, STOP};

    if(key=='1'){
        mc.mode=MANUAL;
        mc.direction=STOP;
    }else if(key=='2'){
        mc.mode=WANDER;
        mc.direction=AUTO;
    }else if(key=='3'){
        mc.mode=FARFROMWALLS;
        mc.direction=AUTO;
    }else if(key=='4'){
        mc.mode=FOLLOWWALLS;
        mc.direction=AUTO;
    }else if(key=='5'){
        mc.mode=GRAFOS;
        mc.direction=AUTO;
    }else if(key=='w' or key=='W'){
        mc.mode=MANUAL;
        mc.direction = FRONT;
    }else if(key=='s' or key=='S'){
        mc.mode=MANUAL;
        mc.direction = BACK;
    }else if(key=='a' or key=='A'){
        mc.mode=MANUAL;
        mc.direction = LEFT;
    }else if(key=='d' or key=='D'){
        mc.mode=MANUAL;
        mc.direction = RIGHT;
    }else if(key==' '){
        mc.mode=MANUAL;
        mc.direction = STOP;
    }else if(key=='m' or key=='M'){  // Salva mapa 
        if(!salvouMapa){
            std::lock_guard<std::mutex> mapLock(getOccupancyMapMutex());
            salvaMatriz(matrizMundo, "matriz.txt");
            std::vector<std::vector<float>> knownMapForSave(
                matrizConhecida.size());
            for (std::size_t row = 0; row < matrizConhecida.size(); ++row)
            {
                knownMapForSave[row].reserve(matrizConhecida[row].size());
                for (const std::uint8_t known : matrizConhecida[row])
                    knownMapForSave[row].push_back(known ? 1.0f : 0.0f);
            }
            salvaMatriz(knownMapForSave, "matriz_conhecida.txt");
            salvouMapa = true;
        }else{
            salvouMapa = false;
        }
    }else if(key=='l' or key=='L'){  // Carrega mapa 
        if(!carregouMapa){
            auto loadedMap = loadMatrix("matriz.txt");
            std::vector<std::vector<float>> loadedKnownMap;
            std::ifstream knownMapFile("matriz_conhecida.txt");
            const bool hasKnownMap = knownMapFile.good();
            knownMapFile.close();
            if (hasKnownMap)
                loadedKnownMap = loadMatrix("matriz_conhecida.txt");
            bool mapReplaced = false;
            {
                std::lock_guard<std::mutex> mapLock(getOccupancyMapMutex());
                const bool dimensionsMatch =
                    loadedMap.size() == matrizMundo.size() &&
                    std::all_of(
                        loadedMap.begin(), loadedMap.end(),
                        [&loadedMap](const auto& row)
                        {
                            return row.size() == loadedMap.size();
                        });
                const bool knownDimensionsMatch =
                    loadedKnownMap.size() == loadedMap.size() &&
                    std::all_of(
                        loadedKnownMap.begin(), loadedKnownMap.end(),
                        [&loadedKnownMap](const auto& row)
                        {
                            return row.size() == loadedKnownMap.size();
                        });
                if (dimensionsMatch)
                {
                    matrizMundo = std::move(loadedMap);
                    if (knownDimensionsMatch)
                    {
                        for (std::size_t row = 0; row < matrizConhecida.size(); ++row)
                        {
                            for (std::size_t col = 0; col < matrizConhecida[row].size(); ++col)
                                matrizConhecida[row][col] =
                                    loadedKnownMap[row][col] > 0.5f ? 1 : 0;
                        }
                    }
                    else
                    {
                        if (hasKnownMap)
                            std::cerr << "A matriz de conhecimento salva tem dimensoes "
                                         "invalidas; inferindo as celulas conhecidas "
                                         "pelos valores do mapa."
                                      << std::endl;
                        for (std::size_t row = 0; row < matrizMundo.size(); ++row)
                        {
                            for (std::size_t col = 0; col < matrizMundo[row].size(); ++col)
                                matrizConhecida[row][col] =
                                    std::abs(matrizMundo[row][col] - 7.5f) > 1e-6f;
                        }
                    }
                    mapReplaced = true;
                }
                else
                    std::cerr << "O mapa salvo nao corresponde a resolucao atual."
                              << std::endl;
            }
            if (mapReplaced)
                markOccupancyMapFullyDirty();
            carregouMapa = true;
        }else{
            carregouMapa = false;
        }
    }
    
    return mc;
}

