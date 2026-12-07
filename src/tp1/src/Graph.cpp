// graphics.cpp
#include "graphics.hpp"
#include "Mapping.hpp"
#include "NavigationGraph.hpp"
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3native.h>
#include <vector>
#include <cmath>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <array>
#include <cctype>
#include <string>
#include <unordered_set>
#include <atomic>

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
    for (const GraphNode& node : graph.nodes) {
        if (node.type == GraphNodeType::Robot)
            continue;
        if (node.type == GraphNodeType::Frontier)
            desenhaPonto(node.x, node.y, 0.012f, 0.0f, 0.8f, 1.0f);
        else
            desenhaPonto(node.x, node.y, 0.012f, 1.0f, 0.5f, 0.0f);
    }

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
}

struct CameraBounds
{
    bool initialized = false;
    float minX = 0.0f;
    float maxX = 0.0f;
    float minY = 0.0f;
    float maxY = 0.0f;
    float fitHalfHeight = 0.12f;
    float halfHeight = 0.12f;
    float zoom = 1.0f;
    float panX = 0.0f;
    float panY = 0.0f;
};

GLFWwindow* graphicsWindow = nullptr;
CameraBounds mainMapCamera;
CameraBounds graphMapCamera;
std::atomic<unsigned long> graphicsNativeWindow{0};

void resetMapCameraUnderCursor(GLFWwindow* window);
bool zoomMapCameraUnderCursor(GLFWwindow* window, double yOffset);

int graphRowOffset = 0;
int graphColumnOffset = 0;
bool frontierSpinnerEditing = false;
std::string frontierSpinnerInput;

struct SpinnerBounds
{
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;
};

SpinnerBounds frontierSpinnerBounds;

std::array<unsigned char, 7> glyph(char character)
{
    switch (character)
    {
    case 'A': return {14, 17, 17, 31, 17, 17, 17};
    case 'B': return {30, 17, 17, 30, 17, 17, 30};
    case 'C': return {14, 17, 16, 16, 16, 17, 14};
    case 'D': return {30, 17, 17, 17, 17, 17, 30};
    case 'E': return {31, 16, 16, 30, 16, 16, 31};
    case 'F': return {31, 16, 16, 30, 16, 16, 16};
    case 'G': return {14, 17, 16, 23, 17, 17, 15};
    case 'H': return {17, 17, 17, 31, 17, 17, 17};
    case 'I': return {14, 4, 4, 4, 4, 4, 14};
    case 'J': return {7, 2, 2, 2, 18, 18, 12};
    case 'K': return {17, 18, 20, 24, 20, 18, 17};
    case 'L': return {16, 16, 16, 16, 16, 16, 31};
    case 'M': return {17, 27, 21, 21, 17, 17, 17};
    case 'N': return {17, 25, 21, 19, 17, 17, 17};
    case 'O': return {14, 17, 17, 17, 17, 17, 14};
    case 'P': return {30, 17, 17, 30, 16, 16, 16};
    case 'Q': return {14, 17, 17, 17, 21, 18, 13};
    case 'R': return {30, 17, 17, 30, 20, 18, 17};
    case 'S': return {15, 16, 16, 14, 1, 1, 30};
    case 'T': return {31, 4, 4, 4, 4, 4, 4};
    case 'U': return {17, 17, 17, 17, 17, 17, 14};
    case 'V': return {17, 17, 17, 17, 17, 10, 4};
    case 'W': return {17, 17, 17, 21, 21, 21, 10};
    case 'X': return {17, 17, 10, 4, 10, 17, 17};
    case 'Y': return {17, 17, 10, 4, 4, 4, 4};
    case 'Z': return {31, 1, 2, 4, 8, 16, 31};
    case '0': return {14, 17, 19, 21, 25, 17, 14};
    case '1': return {4, 12, 4, 4, 4, 4, 14};
    case '2': return {14, 17, 1, 2, 4, 8, 31};
    case '3': return {30, 1, 1, 14, 1, 1, 30};
    case '4': return {2, 6, 10, 18, 31, 2, 2};
    case '5': return {31, 16, 16, 30, 1, 1, 30};
    case '6': return {14, 16, 16, 30, 17, 17, 14};
    case '7': return {31, 1, 2, 4, 8, 8, 8};
    case '8': return {14, 17, 17, 14, 17, 17, 14};
    case '9': return {14, 17, 17, 15, 1, 1, 14};
    case ':': return {0, 4, 4, 0, 4, 4, 0};
    case '.': return {0, 0, 0, 0, 0, 4, 4};
    case '-': return {0, 0, 0, 31, 0, 0, 0};
    case '+': return {0, 4, 4, 31, 4, 4, 0};
    case '/': return {1, 2, 2, 4, 8, 8, 16};
    default: return {0, 0, 0, 0, 0, 0, 0};
    }
}

void drawText(float x, float y, const std::string& text, int scale = 1)
{
    glBegin(GL_QUADS);
    for (char rawCharacter : text)
    {
        const auto rows = glyph(static_cast<char>(
            std::toupper(static_cast<unsigned char>(rawCharacter))));
        for (int row = 0; row < 7; ++row)
        {
            for (int column = 0; column < 5; ++column)
            {
                if ((rows[row] & (1u << (4 - column))) == 0)
                    continue;
                const float left = x + column * scale;
                const float bottom = y + (6 - row) * scale;
                glVertex2f(left, bottom);
                glVertex2f(left + scale, bottom);
                glVertex2f(left + scale, bottom + scale);
                glVertex2f(left, bottom + scale);
            }
        }
        x += 6 * scale;
    }
    glEnd();
}

void drawFrontierSpinner(int x, int y, int width, int height)
{
    frontierSpinnerBounds = {x, y, width, height};
    glColor3f(1.0f, 1.0f, 1.0f);
    glBegin(GL_QUADS);
    glVertex2f(static_cast<float>(x), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y + height));
    glVertex2f(static_cast<float>(x), static_cast<float>(y + height));
    glEnd();

    const int buttonsX = x + width - 18;
    glColor3f(0.88f, 0.88f, 0.88f);
    glBegin(GL_QUADS);
    glVertex2f(static_cast<float>(buttonsX), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y + height));
    glVertex2f(static_cast<float>(buttonsX), static_cast<float>(y + height));
    glEnd();

    glColor3f(0.15f, 0.15f, 0.15f);
    glBegin(GL_LINE_LOOP);
    glVertex2f(static_cast<float>(x), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y));
    glVertex2f(static_cast<float>(x + width), static_cast<float>(y + height));
    glVertex2f(static_cast<float>(x), static_cast<float>(y + height));
    glEnd();

    const float centerX = static_cast<float>(buttonsX + 9);
    const float middleY = static_cast<float>(y + height / 2);
    glBegin(GL_LINES);
    glVertex2f(static_cast<float>(buttonsX), middleY);
    glVertex2f(static_cast<float>(x + width), middleY);
    glVertex2f(static_cast<float>(buttonsX), static_cast<float>(y));
    glVertex2f(static_cast<float>(buttonsX), static_cast<float>(y + height));
    glEnd();

    glBegin(GL_TRIANGLES);
    glVertex2f(centerX, static_cast<float>(y + height - 4));
    glVertex2f(centerX - 4.0f, middleY + 2.0f);
    glVertex2f(centerX + 4.0f, middleY + 2.0f);
    glVertex2f(centerX, static_cast<float>(y + 4));
    glVertex2f(centerX - 4.0f, middleY - 2.0f);
    glVertex2f(centerX + 4.0f, middleY - 2.0f);
    glEnd();

    const std::string value = frontierSpinnerEditing
        ? frontierSpinnerInput
        : std::to_string(getMinimumFrontierClusterSize());
    drawText(static_cast<float>(x + 6),
             static_cast<float>(y + (height - 7) / 2), value, 1);
}

void commitFrontierSpinnerInput()
{
    if (!frontierSpinnerInput.empty())
    {
        std::size_t value = 0;
        for (char digit : frontierSpinnerInput)
        {
            value = value * 10 + static_cast<std::size_t>(digit - '0');
            if (value >= 1000000)
            {
                value = 1000000;
                break;
            }
        }
        if (value > 0)
            setMinimumFrontierClusterSize(value);
    }
    frontierSpinnerInput.clear();
    frontierSpinnerEditing = false;
}

void stepFrontierSpinner(int step)
{
    const std::size_t current = getMinimumFrontierClusterSize();
    if (step > 0)
        setMinimumFrontierClusterSize(current + 1);
    else if (current > 1)
        setMinimumFrontierClusterSize(current - 1);
}

void frontierSpinnerMouseCallback(
    GLFWwindow* window, int button, int action, int)
{
    if (action != GLFW_PRESS)
        return;

    if (button == GLFW_MOUSE_BUTTON_MIDDLE)
    {
        resetMapCameraUnderCursor(window);
        return;
    }

    if (button != GLFW_MOUSE_BUTTON_LEFT)
        return;

    double cursorX = 0.0;
    double cursorY = 0.0;
    int windowWidth = 0;
    int windowHeight = 0;
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetCursorPos(window, &cursorX, &cursorY);
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    const int framebufferX = static_cast<int>(
        cursorX * framebufferWidth / std::max(windowWidth, 1));
    const int framebufferY = framebufferHeight - static_cast<int>(
        cursorY * framebufferHeight / std::max(windowHeight, 1));
    const SpinnerBounds& bounds = frontierSpinnerBounds;
    const bool inside =
        framebufferX >= bounds.x && framebufferX < bounds.x + bounds.width &&
        framebufferY >= bounds.y && framebufferY < bounds.y + bounds.height;

    if (frontierSpinnerEditing)
        commitFrontierSpinnerInput();

    if (!inside)
        return;

    const int buttonsX = bounds.x + bounds.width - 18;
    if (framebufferX >= buttonsX)
    {
        const int middleY = bounds.y + bounds.height / 2;
        stepFrontierSpinner(framebufferY >= middleY ? 1 : -1);
        return;
    }

    frontierSpinnerEditing = true;
    frontierSpinnerInput.clear();
}

void frontierSpinnerKeyCallback(
    GLFWwindow*, int key, int, int action, int)
{
    if (!frontierSpinnerEditing ||
        (action != GLFW_PRESS && action != GLFW_REPEAT))
        return;

    if (key == GLFW_KEY_BACKSPACE)
    {
        if (!frontierSpinnerInput.empty())
            frontierSpinnerInput.pop_back();
    }
    else if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER)
    {
        commitFrontierSpinnerInput();
    }
    else if (key == GLFW_KEY_ESCAPE)
    {
        frontierSpinnerInput.clear();
        frontierSpinnerEditing = false;
    }
    else if (key == GLFW_KEY_UP || key == GLFW_KEY_DOWN)
    {
        commitFrontierSpinnerInput();
        stepFrontierSpinner(key == GLFW_KEY_UP ? 1 : -1);
    }
}

void frontierSpinnerCharacterCallback(GLFWwindow*, unsigned int codepoint)
{
    if (frontierSpinnerEditing && codepoint >= '0' && codepoint <= '9' &&
        frontierSpinnerInput.size() < 7)
        frontierSpinnerInput.push_back(static_cast<char>(codepoint));
}

void setScreenProjection(int width, int height)
{
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, 0, height, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

float cameraBaseCenterX(const CameraBounds& camera)
{
    return (camera.minX + camera.maxX) * 0.5f;
}

float cameraBaseCenterY(const CameraBounds& camera)
{
    return (camera.minY + camera.maxY) * 0.5f;
}

float cameraCenterX(const CameraBounds& camera)
{
    return cameraBaseCenterX(camera) + camera.panX;
}

float cameraCenterY(const CameraBounds& camera)
{
    return cameraBaseCenterY(camera) + camera.panY;
}

struct GraphicsLayout
{
    int leftWidth;
    int rightWidth;
    int rightTopHeight;
    int rightBottomHeight;
};

GraphicsLayout graphicsLayout(int width, int height)
{
    const int leftWidth = width * 60 / 100;
    const int rightWidth = width - leftWidth;
    const int rightTopHeight = height * 52 / 100;
    return {
        leftWidth,
        rightWidth,
        rightTopHeight,
        height - rightTopHeight
    };
}

struct MapViewport
{
    CameraBounds* camera;
    int x;
    int y;
    int width;
    int height;
};

bool mapViewportAt(
    int cursorX,
    int cursorY,
    int framebufferWidth,
    int framebufferHeight,
    MapViewport& viewport)
{
    const GraphicsLayout layout =
        graphicsLayout(framebufferWidth, framebufferHeight);
    if (cursorX >= 0 && cursorX < layout.leftWidth)
    {
        viewport = {&mainMapCamera, 0, 0, layout.leftWidth, framebufferHeight};
        return true;
    }

    if (cursorX >= layout.leftWidth && cursorX < framebufferWidth &&
        cursorY >= layout.rightBottomHeight)
    {
        viewport = {
            &graphMapCamera,
            layout.leftWidth,
            layout.rightBottomHeight,
            layout.rightWidth,
            layout.rightTopHeight
        };
        return true;
    }

    return false;
}

bool cursorViewport(
    GLFWwindow* window,
    MapViewport& viewport,
    double& localX,
    double& localY)
{
    double cursorX = 0.0;
    double cursorY = 0.0;
    int windowWidth = 0;
    int windowHeight = 0;
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetCursorPos(window, &cursorX, &cursorY);
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    if (windowWidth <= 0 || windowHeight <= 0 ||
        framebufferWidth <= 0 || framebufferHeight <= 0)
        return false;

    const int framebufferX = static_cast<int>(
        cursorX * framebufferWidth / windowWidth);
    const int framebufferY = framebufferHeight - static_cast<int>(
        cursorY * framebufferHeight / windowHeight);
    if (!mapViewportAt(
            framebufferX, framebufferY, framebufferWidth, framebufferHeight,
            viewport))
        return false;

    localX = framebufferX - viewport.x;
    localY = framebufferY - viewport.y;
    return true;
}

void resetMapCameraUnderCursor(GLFWwindow* window)
{
    MapViewport viewport{};
    double localX = 0.0;
    double localY = 0.0;
    if (!cursorViewport(window, viewport, localX, localY))
        return;

    viewport.camera->zoom = 1.0f;
    viewport.camera->panX = 0.0f;
    viewport.camera->panY = 0.0f;
    viewport.camera->halfHeight = viewport.camera->fitHalfHeight;
}

bool zoomMapCameraUnderCursor(GLFWwindow* window, double yOffset)
{
    MapViewport viewport{};
    double localX = 0.0;
    double localY = 0.0;
    if (!cursorViewport(window, viewport, localX, localY) ||
        !viewport.camera->initialized || viewport.height <= 0 || viewport.width <= 0)
        return false;

    CameraBounds& camera = *viewport.camera;
    const float aspectRatio =
        static_cast<float>(viewport.width) / viewport.height;
    const float halfWidth = camera.halfHeight * aspectRatio;
    const float horizontalAnchor =
        static_cast<float>(2.0 * localX / viewport.width - 1.0);
    const float verticalAnchor =
        static_cast<float>(2.0 * localY / viewport.height - 1.0);
    const float worldX = cameraCenterX(camera) + horizontalAnchor * halfWidth;
    const float worldY = cameraCenterY(camera) + verticalAnchor * camera.halfHeight;

    camera.zoom = std::clamp(
        camera.zoom * std::pow(0.85f, static_cast<float>(yOffset)),
        0.05f, 20.0f);
    camera.halfHeight = camera.fitHalfHeight * camera.zoom;
    const float newHalfWidth = camera.halfHeight * aspectRatio;
    const float newCenterX = worldX - horizontalAnchor * newHalfWidth;
    const float newCenterY = worldY - verticalAnchor * camera.halfHeight;
    camera.panX = newCenterX - cameraBaseCenterX(camera);
    camera.panY = newCenterY - cameraBaseCenterY(camera);
    return true;
}

void updateCamera(CameraBounds& camera, const Position& robot, float aspectRatio)
{
    constexpr float margin = 0.10f;
    if (!camera.initialized)
    {
        camera.minX = camera.maxX = robot.x;
        camera.minY = camera.maxY = robot.y;
        camera.initialized = true;
    }
    else
    {
        camera.minX = std::min(camera.minX, robot.x);
        camera.maxX = std::max(camera.maxX, robot.x);
        camera.minY = std::min(camera.minY, robot.y);
        camera.maxY = std::max(camera.maxY, robot.y);
    }

    const float halfWidth = (camera.maxX - camera.minX) * 0.5f + margin;
    const float halfHeight = (camera.maxY - camera.minY) * 0.5f + margin;
    camera.fitHalfHeight = std::max(
        {camera.fitHalfHeight, halfHeight,
         halfWidth / std::max(aspectRatio, 0.1f)});
    camera.halfHeight = camera.fitHalfHeight * camera.zoom;
}

void setWorldProjection(const CameraBounds& camera, int width, int height)
{
    const float aspectRatio = static_cast<float>(width) / std::max(height, 1);
    const float centerX = cameraCenterX(camera);
    const float centerY = cameraCenterY(camera);
    const float halfWidth = camera.halfHeight * aspectRatio;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(centerX - halfWidth, centerX + halfWidth,
            centerY - camera.halfHeight, centerY + camera.halfHeight, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void drawGraphNodeIndices(
    const CameraBounds& camera,
    const NavigationGraph& graph,
    int width,
    int height)
{
    const float aspectRatio = static_cast<float>(width) / std::max(height, 1);
    const float centerX = cameraCenterX(camera);
    const float centerY = cameraCenterY(camera);
    const float halfWidth = camera.halfHeight * aspectRatio;
    const float left = centerX - halfWidth;
    const float bottom = centerY - camera.halfHeight;

    glColor3f(0.0f, 0.0f, 0.0f);
    for (std::size_t index = 0; index < graph.nodes.size(); ++index)
    {
        const GraphNode& node = graph.nodes[index];
        const float x = (node.x - left) / (2.0f * halfWidth) * width;
        const float y = (node.y - bottom) / (2.0f * camera.halfHeight) * height;
        const std::string label = std::to_string(index);
        const float labelX = x - 3.0f * label.size();
        const float labelY = y - 3.5f;
        drawText(labelX + 1.0f, labelY - 1.0f, label, 1);
        glColor3f(1.0f, 1.0f, 1.0f);
        drawText(labelX, labelY, label, 1);
        drawText(labelX + 1.0f, labelY, label, 1);
        glColor3f(0.0f, 0.0f, 0.0f);
    }
}

void drawMap(const CameraBounds& camera, int x, int y, int width, int height,
             const Position& robot, const NavigationGraph& graph, bool showGraph)
{
    glViewport(x, y, width, height);
    setWorldProjection(camera, width, height);
    pintaCelulas(matrizMundo, grid.inicio, grid.passo);
    if (showGraph)
    {
        desenhaRobo(robot);
        desenhaGrafo(graph);
    }
    else
    {
        desenhaCaminho(caminho);
        desenhaSensores(robot);
        desenhaDirecao(robot);
        desenhaRobo(robot);
    }

    glViewport(x, y, width, height);
    setScreenProjection(width, height);
    if (showGraph)
        drawGraphNodeIndices(camera, graph, width, height);
    glColor3f(0.05f, 0.05f, 0.05f);
    drawText(12, height - 20, showGraph ? "MAPA DE GRAFO" : "MAPA PRINCIPAL", 2);
}

const char* nodeTypeName(GraphNodeType type)
{
    switch (type)
    {
    case GraphNodeType::Robot: return "ROBO";
    case GraphNodeType::Frontier: return "FRONTEIRA";
    case GraphNodeType::Junction: return "JUNCAO";
    }
    return "UNKNOWN";
}

void drawGraphInformation(const NavigationGraph& graph, int x, int y,
                          int width, int height)
{
    glViewport(x, y, width, height);
    setScreenProjection(width, height);
    glColor3f(0.05f, 0.05f, 0.05f);

    const int listWidth = width * 38 / 100;
    const int rowHeight = 14;
    const int firstListRowY = height - 84;
    const int visibleRows =
        std::max(0, firstListRowY + rowHeight) / rowHeight;
    const int firstRow = std::min(
        graphRowOffset,
        std::max(0, static_cast<int>(graph.nodes.size()) - visibleRows));
    const int lastRow = std::min(
        static_cast<int>(graph.nodes.size()), firstRow + visibleRows);

    drawText(10, height - 20,
             "NOS " + std::to_string(graph.nodes.size()) +
                 " LIGACOES " + std::to_string(graph.edges.size()), 1);
    drawText(10, height - 39, "MIN PONTOS", 1);
    drawFrontierSpinner(80, height - 48, 72, 24);
    frontierSpinnerBounds.x += x;
    frontierSpinnerBounds.y += y;
    drawText(10, height - 68, "ID", 1);
    drawText(34, height - 68, "TIPO", 1);
    for (int row = firstRow; row < lastRow; ++row)
    {
        const GraphNode& node = graph.nodes[static_cast<std::size_t>(row)];
        const int textY = firstListRowY - (row - firstRow) * rowHeight;
        drawText(10, textY, std::to_string(row), 1);
        drawText(34, textY, nodeTypeName(node.type), 1);
    }

    glColor3f(0.35f, 0.35f, 0.35f);
    glBegin(GL_LINES);
    glVertex2f(static_cast<float>(listWidth), 0);
    glVertex2f(static_cast<float>(listWidth), static_cast<float>(height));
    glEnd();

    const int matrixX = listWidth + 6;
    const int tableX = matrixX + 24;
    const int matrixWidth = width - tableX - 4;
    constexpr int cellSize = 18;
    const int matrixTop = height - 42;
    const int visibleMatrixRows = std::max(0, (matrixTop - 4) / cellSize);
    const int visibleMatrixColumns = std::max(0, matrixWidth / cellSize);
    const int firstMatrixRow = std::min(
        graphRowOffset,
        std::max(0, static_cast<int>(graph.nodes.size()) - visibleMatrixRows));
    const int firstMatrixColumn = std::min(
        graphColumnOffset,
        std::max(0, static_cast<int>(graph.nodes.size()) - visibleMatrixColumns));
    const int matrixRows = std::min(
        static_cast<int>(graph.nodes.size()), firstMatrixRow + visibleMatrixRows);
    const int matrixColumns = std::min(
        static_cast<int>(graph.nodes.size()), firstMatrixColumn + visibleMatrixColumns);
    std::unordered_set<std::size_t> connectedPairs;
    connectedPairs.reserve(graph.edges.size());
    for (const GraphEdge& edge : graph.edges)
    {
        if (edge.from >= graph.nodes.size() || edge.to >= graph.nodes.size())
            continue;
        const std::size_t from = std::min(edge.from, edge.to);
        const std::size_t to = std::max(edge.from, edge.to);
        connectedPairs.insert(from * graph.nodes.size() + to);
    }

    drawText(static_cast<float>(matrixX), static_cast<float>(height - 14),
             "DISTANCIA (M)", 1);
    const int scissorX = x + matrixX;
    glEnable(GL_SCISSOR_TEST);
    glScissor(scissorX, y, std::max(width - matrixX - 4, 0), height);

    for (int column = firstMatrixColumn; column < matrixColumns; ++column)
    {
        const int cellX = tableX + (column - firstMatrixColumn) * cellSize;
        drawText(static_cast<float>(cellX + 1), static_cast<float>(matrixTop),
                 std::to_string(column), 1);
    }

    for (int row = firstMatrixRow; row < matrixRows; ++row)
    {
        const int cellY = matrixTop - (row - firstMatrixRow + 1) * cellSize;
        glColor3f(0.05f, 0.05f, 0.05f);
        drawText(static_cast<float>(matrixX),
                 static_cast<float>(cellY + 5), std::to_string(row), 1);
        for (int column = firstMatrixColumn; column < matrixColumns; ++column)
        {
            const std::size_t from = std::min(
                static_cast<std::size_t>(row), static_cast<std::size_t>(column));
            const std::size_t to = std::max(
                static_cast<std::size_t>(row), static_cast<std::size_t>(column));
            const bool connected = connectedPairs.count(
                from * graph.nodes.size() + to) != 0;
            const int cellX = tableX + (column - firstMatrixColumn) * cellSize;
            glColor3f(connected ? 0.25f : 0.88f, connected ? 0.65f : 0.88f,
                      connected ? 0.30f : 0.88f);
            glBegin(GL_QUADS);
            glVertex2f(static_cast<float>(cellX), static_cast<float>(cellY));
            glVertex2f(static_cast<float>(cellX + cellSize - 1), static_cast<float>(cellY));
            glVertex2f(static_cast<float>(cellX + cellSize - 1), static_cast<float>(cellY + cellSize - 1));
            glVertex2f(static_cast<float>(cellX), static_cast<float>(cellY + cellSize - 1));
            glEnd();

            glColor3f(0.05f, 0.05f, 0.05f);
            const float distanceMeters =
                std::hypot(graph.nodes[static_cast<std::size_t>(row)].x -
                               graph.nodes[static_cast<std::size_t>(column)].x,
                           graph.nodes[static_cast<std::size_t>(row)].y -
                               graph.nodes[static_cast<std::size_t>(column)].y) /
                scaleFactor;
            const std::string distance = std::to_string(
                static_cast<int>(distanceMeters));
            const float textX = static_cast<float>(cellX) +
                std::max(0.0f, (cellSize - 6.0f * distance.size()) * 0.5f);
            drawText(textX, static_cast<float>(cellY + 5), distance, 1);
        }
    }
    glDisable(GL_SCISSOR_TEST);

    glViewport(x, y, width, height);
    setScreenProjection(width, height);
    glColor3f(0.35f, 0.35f, 0.35f);
    glBegin(GL_LINES);
    glVertex2f(0, static_cast<float>(height - 1));
    glVertex2f(static_cast<float>(width), static_cast<float>(height - 1));
    glEnd();
}

void graphScrollCallback(GLFWwindow* window, double, double yOffset)
{
    if (zoomMapCameraUnderCursor(window, yOffset))
        return;

    double cursorX = 0.0;
    double cursorY = 0.0;
    int windowWidth = 0;
    int windowHeight = 0;
    glfwGetCursorPos(window, &cursorX, &cursorY);
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    if (cursorX < windowWidth * 0.60 || cursorY < windowHeight * 0.50)
        return;

    const bool shiftHeld =
        glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    int& offset = shiftHeld ? graphColumnOffset : graphRowOffset;
    offset = std::max(0, offset - static_cast<int>(yOffset * 3.0));
}

unsigned long initializeGraphicsWindow()
{
    if (!glfwInit())
        return 0;

    const int width = 1100;
    const int height = 800;
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    graphicsWindow = glfwCreateWindow(
        width, height, "Mapas e Grafo de Navegacao", NULL, NULL);
    if (!graphicsWindow)
    {
        glfwTerminate();
        return 0;
    }

    glfwMakeContextCurrent(graphicsWindow);
    glfwSetScrollCallback(graphicsWindow, graphScrollCallback);
    glfwSetMouseButtonCallback(graphicsWindow, frontierSpinnerMouseCallback);
    glfwSetKeyCallback(graphicsWindow, frontierSpinnerKeyCallback);
    glfwSetCharCallback(graphicsWindow, frontierSpinnerCharacterCallback);
    glClearColor(1, 1, 1, 1);
    mainMapCamera = CameraBounds{};
    graphMapCamera = CameraBounds{};
    graphicsNativeWindow.store(
        static_cast<unsigned long>(glfwGetX11Window(graphicsWindow)),
        std::memory_order_release);
    return graphicsNativeWindow.load(std::memory_order_acquire);
}

void showGraphicsWindow()
{
    if (graphicsWindow)
        glfwShowWindow(graphicsWindow);
}

void renderGraphicsFrame()
{
    if (!graphicsWindow)
        return;

    glfwMakeContextCurrent(graphicsWindow);
    glfwPollEvents();

    Position posRobo = {
        roboPosicao.x * scaleFactor - offset[0],
        roboPosicao.y * scaleFactor - offset[1],
        roboPosicao.theta
    };
    if (caminho.empty() || !caminho.back().isEqual(posRobo, 0.001f))
        caminho.push_back(posRobo);

    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(graphicsWindow, &framebufferWidth, &framebufferHeight);
    if (framebufferWidth < 3 || framebufferHeight < 3)
        return;
    const GraphicsLayout layout =
        graphicsLayout(framebufferWidth, framebufferHeight);
    updateCamera(mainMapCamera, posRobo,
                 static_cast<float>(layout.leftWidth) /
                     std::max(framebufferHeight, 1));
    updateCamera(graphMapCamera, posRobo,
                 static_cast<float>(layout.rightWidth) /
                     std::max(layout.rightTopHeight, 1));
    const NavigationGraph graph = getNavigationGraphSnapshot();

    glClear(GL_COLOR_BUFFER_BIT);
    drawMap(mainMapCamera, 0, 0, layout.leftWidth, framebufferHeight,
            posRobo, graph, false);
    drawMap(graphMapCamera, layout.leftWidth, layout.rightBottomHeight,
            layout.rightWidth, layout.rightTopHeight,
            posRobo, graph, true);
    drawGraphInformation(
        graph, layout.leftWidth, 0, layout.rightWidth, layout.rightBottomHeight);

    glViewport(0, 0, framebufferWidth, framebufferHeight);
    setScreenProjection(framebufferWidth, framebufferHeight);
    glColor3f(0.35f, 0.35f, 0.35f);
    glBegin(GL_LINES);
    glVertex2f(static_cast<float>(layout.leftWidth), 0);
    glVertex2f(static_cast<float>(layout.leftWidth), static_cast<float>(framebufferHeight));
    glVertex2f(static_cast<float>(layout.leftWidth),
               static_cast<float>(layout.rightBottomHeight));
    glVertex2f(static_cast<float>(framebufferWidth),
               static_cast<float>(layout.rightBottomHeight));
    glEnd();

    glfwSwapBuffers(graphicsWindow);
}

void shutdownGraphicsWindow()
{
    if (graphicsWindow)
    {
        glfwDestroyWindow(graphicsWindow);
        graphicsWindow = nullptr;
    }
    graphicsNativeWindow.store(0, std::memory_order_release);
    glfwTerminate();
}