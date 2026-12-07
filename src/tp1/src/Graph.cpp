// graphics.cpp
#include "graphics.hpp"
#include "Mapping.hpp"
#include "NavigationGraph.hpp"
#include <GLFW/glfw3.h>
#include <vector>
#include <cmath>
#include <iostream>
#include <fstream>
#include <algorithm>

// Variável global ou extern para compartilhar posição do robô
extern Position roboPosicao;
extern float scaleFactor;
extern std::vector<float> sonares;
extern std::vector<float> offset;
extern std::vector<double> sensorAngles;


// Histórico de posições
extern std::vector<Position> caminho;

// Cria Grade e Matrizes
extern GridInfo grid;
extern int size;  
extern std::vector<std::vector<float>> matrizMundo;
extern std::vector<std::vector<int>> matrizPath;


void desenhaGrade(float inicio, float fim, float passo) {
    glColor3f(0.85f, 0.0f, 0.0f);
    glLineWidth(0.5f);
    glBegin(GL_LINES);

    int numLinhas = static_cast<int>((fim - inicio) / passo) + 1;

    // Linhas verticais
    for (int i = 0; i < numLinhas; ++i) {
        float x = inicio + i * passo;
        glVertex2f(x, inicio);
        glVertex2f(x, fim);
    }

    // Linhas horizontais
    for (int i = 0; i < numLinhas; ++i) {
        float y = inicio + i * passo;
        glVertex2f(inicio, y);
        glVertex2f(fim, y);
    }

    glEnd();
}

void pintaCelulas(const std::vector<std::vector<float>>& matriz, float inicio, float passo) {
    int linhas = matriz.size();
    int colunas = matriz[0].size();

    for (int i = 0; i < linhas; ++i) {
        for (int j = 0; j < colunas; ++j) {
            float x = inicio + j * passo;
            float y = inicio + i * passo;

            float matVal = matriz[i][j];
            if(matVal >= 1){
                matVal = matVal/15.0f;
            }
            float cellColor = 1.0f * (1 - matVal);

            glColor3f(cellColor, cellColor, cellColor);

            glBegin(GL_QUADS);
                glVertex2f(x, y);
                glVertex2f(x + passo, y);
                glVertex2f(x + passo, y + passo);
                glVertex2f(x, y + passo);
            glEnd();
        
        }
    }
}

void desenhaCaminho(const std::vector<Position>& caminho) {
    glColor3f(1.0f, 0.0f, 0.0f);
    glBegin(GL_LINE_STRIP);
    for (const auto& pos : caminho) {
        glVertex2f(pos.x, pos.y);
    }
    glEnd();
}

void desenhaSensores(const Position& posRobo) {
    if (sonares.size() < 16) return;

    glLineWidth(1.0f);
    for (int i = 0; i <= 15; i++) {
        float sensorLength = std::min(sonares[i], 2.0f) * scaleFactor;
        float xFinal = posRobo.x + cos(posRobo.theta - sensorAngles[i] * M_PI / 180) * sensorLength;
        float yFinal = posRobo.y + sin(posRobo.theta - sensorAngles[i] * M_PI / 180) * sensorLength;

        glBegin(GL_LINES);
        if (i == 0 || i == 7 || i == 8 || i == 15)
            glColor3f(0.9f, 0.1f, 0.9f);
        else
            glColor3f(0.9f, 0.7f, 0.1f);

        glVertex2f(posRobo.x, posRobo.y);
        glVertex2f(xFinal, yFinal);
        glEnd();
    }
}

void desenhaRobo(const Position& posRobo) {
    glColor3f(0.0f, 0.0f, 0.8f);
    float tamanho = 0.01f;
    int numSegmentos = 30;

    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(posRobo.x, posRobo.y);
    for (int i = 0; i <= numSegmentos; i++) {
        float angulo = 2.0f * M_PI * i / numSegmentos;
        float x = posRobo.x + cos(angulo) * tamanho;
        float y = posRobo.y + sin(angulo) * tamanho;
        glVertex2f(x, y);
    }
    glEnd();
}

void desenhaDirecao(const Position& posRobo) {
    float comprimentoLinha = 0.05f;
    float xFinal = posRobo.x + cos(posRobo.theta) * comprimentoLinha;
    float yFinal = posRobo.y + sin(posRobo.theta) * comprimentoLinha;

    glColor3f(0.1f, 0.6f, 0.2f);
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    glVertex2f(posRobo.x, posRobo.y);
    glVertex2f(xFinal, yFinal);
    glEnd();
}

void desenhaPonto(float x, float y, float raio, float r, float g, float b) {
    glColor3f(r, g, b);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(x, y);
    for (int i = 0; i <= 20; ++i) {
        const float angulo = 2.0f * M_PI * i / 20.0f;
        glVertex2f(x + std::cos(angulo) * raio, y + std::sin(angulo) * raio);
    }
    glEnd();
}

void desenhaGrafo(const NavigationGraph& graph) {
    glLineWidth(1.5f);
    glColor3f(0.1f, 0.8f, 0.2f);
    glBegin(GL_LINES);
    for (const GraphEdge& edge : graph.edges) {
        if (edge.from >= graph.nodes.size() || edge.to >= graph.nodes.size())
            continue;
        glVertex2f(graph.nodes[edge.from].x, graph.nodes[edge.from].y);
        glVertex2f(graph.nodes[edge.to].x, graph.nodes[edge.to].y);
    }
    glEnd();

    for (const GraphNode& node : graph.nodes) {
        if (node.type == GraphNodeType::Robot)
            continue;
        if (node.type == GraphNodeType::Frontier)
            desenhaPonto(node.x, node.y, 0.012f, 0.0f, 0.8f, 1.0f);
        else if (node.type == GraphNodeType::FrontierJunction) {
            desenhaPonto(node.x, node.y, 0.014f, 0.0f, 0.8f, 1.0f);
            desenhaPonto(node.x, node.y, 0.007f, 1.0f, 0.5f, 0.0f);
        }
        else
            desenhaPonto(node.x, node.y, 0.012f, 1.0f, 0.5f, 0.0f);
    }
}

void configuraVisualizacao(GLFWwindow* window, int width, int height) {
    glfwMakeContextCurrent(window);
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(grid.inicio, grid.fim, grid.inicio, grid.fim, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glClearColor(1, 1, 1, 1);
}

void* graphicsThreadFunction(void* arg) {
    if (!glfwInit()) return NULL;

    int width = 600, height = 600;

    GLFWwindow* window = glfwCreateWindow(width, height, "Mapping", NULL, NULL);
    GLFWwindow* graphWindow = glfwCreateWindow(width, height, "Graph", NULL, NULL);

    if (!window || !graphWindow) {
        if (window)
            glfwDestroyWindow(window);
        if (graphWindow)
            glfwDestroyWindow(graphWindow);
        glfwTerminate();
        return NULL;
    }

    configuraVisualizacao(window, width, height);
    configuraVisualizacao(graphWindow, width, height);

    while (!glfwWindowShouldClose(window) &&
           !glfwWindowShouldClose(graphWindow)) {
        Position posRobo = {
            roboPosicao.x * scaleFactor - offset[0], 
            roboPosicao.y * scaleFactor - offset[1],
            roboPosicao.theta
        };
        caminho.push_back(posRobo);

        glfwMakeContextCurrent(window);
        glClear(GL_COLOR_BUFFER_BIT);
        pintaCelulas(matrizMundo, grid.inicio, grid.passo);
        desenhaCaminho(caminho);
        desenhaSensores(posRobo);
        desenhaRobo(posRobo);
        desenhaDirecao(posRobo);
        glfwSwapBuffers(window);

        glfwMakeContextCurrent(graphWindow);
        glClear(GL_COLOR_BUFFER_BIT);
        pintaCelulas(matrizMundo, grid.inicio, grid.passo);
        desenhaGrafo(getNavigationGraphSnapshot());
        desenhaRobo(posRobo);
        glfwSwapBuffers(graphWindow);

        glfwPollEvents();
    }

    glfwDestroyWindow(window);
    glfwDestroyWindow(graphWindow);
    glfwTerminate();
    return NULL;
}