// graphics.cpp
#include "graphics.hpp"
#include "Mapping.hpp"
#include "NavigationGraph.hpp"
#include "PerformanceLog.hpp"
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3native.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include <array>
#include <cctype>
#include <string>
#include <unordered_set>
#include <atomic>
#include <chrono>
#include <cstdint>

// Variável global ou extern para compartilhar posição do robô
extern Position roboPosicao;
extern float scaleFactor;
extern std::vector<float> offset;


// Histórico de posições
extern std::vector<Position> caminho;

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

void desenhaCaminho(const std::vector<Position>& caminho) {
    glColor3f(1.0f, 0.0f, 0.0f);
    glBegin(GL_LINE_STRIP);
    for (const auto& pos : caminho) {
        glVertex2f(pos.x, pos.y);
    }
    glEnd();
}

void desenhaCampoVisao(const Position& posRobo) {
    constexpr int segments = 64;
    const float visionRadius = kLaserMaxRangeMeters * scaleFactor;
    const float startAngle = posRobo.theta - static_cast<float>(M_PI_2);
    const float endAngle = posRobo.theta + static_cast<float>(M_PI_2);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.05f, 0.45f, 1.0f, 0.18f);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(posRobo.x, posRobo.y);
    for (int segment = 0; segment <= segments; ++segment) {
        const float fraction = static_cast<float>(segment) / segments;
        const float angle = startAngle + fraction * (endAngle - startAngle);
        glVertex2f(
            posRobo.x + visionRadius * std::cos(angle),
            posRobo.y + visionRadius * std::sin(angle));
    }
    glEnd();

    glColor4f(0.05f, 0.30f, 0.75f, 0.45f);
    glLineWidth(1.0f);
    glBegin(GL_LINE_STRIP);
    for (int segment = 0; segment <= segments; ++segment) {
        const float fraction = static_cast<float>(segment) / segments;
        const float angle = startAngle + fraction * (endAngle - startAngle);
        glVertex2f(
            posRobo.x + visionRadius * std::cos(angle),
            posRobo.y + visionRadius * std::sin(angle));
    }
    glEnd();
    glBegin(GL_LINES);
    glVertex2f(posRobo.x, posRobo.y);
    glVertex2f(
        posRobo.x + visionRadius * std::cos(startAngle),
        posRobo.y + visionRadius * std::sin(startAngle));
    glVertex2f(posRobo.x, posRobo.y);
    glVertex2f(
        posRobo.x + visionRadius * std::cos(endAngle),
        posRobo.y + visionRadius * std::sin(endAngle));
    glEnd();
    glDisable(GL_BLEND);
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

struct CameraBounds;

float graphNodeRadiusPixels(const CameraBounds& camera, int height);
void desenhaGrafo(
    const NavigationGraph& graph,
    const CameraBounds& camera,
    int height,
    bool drawSkeleton);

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

float graphNodeRadiusPixels(const CameraBounds& camera, int height)
{
    if (height <= 0)
        return 6.0f;

    const float fitHalfHeight = std::max(camera.fitHalfHeight, 0.0001f);
    const float halfHeight = std::max(camera.halfHeight, 0.0001f);
    const float baseRadius = std::clamp(
        0.012f * height / (2.0f * fitHalfHeight), 6.0f, 12.0f);
    const float magnification = fitHalfHeight / halfHeight;
    return std::clamp(baseRadius * magnification, 3.0f, 18.0f);
}

void desenhaGrafo(
    const NavigationGraph& graph,
    const CameraBounds& camera,
    int height,
    bool drawSkeleton)
{
    glLineWidth(1.5f);
    glColor3f(0.1f, 0.8f, 0.2f);
    glBegin(GL_LINES);
    for (const GraphEdge& edge : graph.edges)
    {
        if (edge.from >= graph.nodes.size() || edge.to >= graph.nodes.size())
            continue;
        glVertex2f(graph.nodes[edge.from].x, graph.nodes[edge.from].y);
        glVertex2f(graph.nodes[edge.to].x, graph.nodes[edge.to].y);
    }
    glEnd();

    if (drawSkeleton)
    {
        glPointSize(3.0f);
        glColor3f(1.0f, 0.0f, 0.0f);
        glBegin(GL_POINTS);
        for (const CellCenter& point : graph.skeleton)
            glVertex2f(point.x, point.y);
        glEnd();
    }

    const float nodeRadius =
        graphNodeRadiusPixels(camera, height) *
        (2.0f * camera.halfHeight / std::max(height, 1));
    for (const GraphNode& node : graph.nodes)
    {
        if (node.type == GraphNodeType::Robot)
            continue;
        if (node.type == GraphNodeType::Frontier)
            desenhaPonto(node.x, node.y, nodeRadius, 0.0f, 0.8f, 1.0f);
        else if (node.type == GraphNodeType::Loop)
            desenhaPonto(node.x, node.y, nodeRadius, 0.8f, 0.0f, 1.0f);
        else
            desenhaPonto(node.x, node.y, nodeRadius, 1.0f, 0.5f, 0.0f);
    }
}

void desenhaNoRobo(
    const NavigationGraph& graph,
    const CameraBounds& camera,
    int height)
{
    const float robotRadius =
        graphNodeRadiusPixels(camera, height) *
        (2.0f * camera.halfHeight / std::max(height, 1));
    for (const GraphNode& node : graph.nodes)
    {
        if (node.type == GraphNodeType::Robot)
        {
            desenhaPonto(
                node.x, node.y, robotRadius, 0.0f, 0.0f, 0.8f);
            return;
        }
    }
}

GLFWwindow* graphicsWindow = nullptr;
CameraBounds mainMapCamera;
CameraBounds graphMapCamera;
std::atomic<unsigned long> graphicsNativeWindow{0};

struct MapTextureCache
{
    GLuint texture = 0;
    int width = 0;
    int height = 0;
    float origin = 0.0f;
    float cellSize = 0.0f;
    std::uint64_t revision = 0;
};

MapTextureCache mapTextureCache;
std::uint64_t renderedFrames = 0;

void resetMapCameraUnderCursor(GLFWwindow* window);
bool zoomMapCameraUnderCursor(GLFWwindow* window, double yOffset);

int graphRowOffset = 0;
int graphColumnOffset = 0;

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
    int graphWidth;
    int sideWidth;
    int mapHeight;
    int graphOnlyHeight;
    int infoHeight;
};

GraphicsLayout graphicsLayout(int width, int height)
{
    const int graphWidth = width * 72 / 100;
    const int sideWidth = width - graphWidth;
    const int mapHeight = height * 36 / 100;
    const int graphOnlyHeight = height * 24 / 100;
    return {
        graphWidth,
        sideWidth,
        mapHeight,
        graphOnlyHeight,
        height - mapHeight - graphOnlyHeight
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

void updateMapTexture(
    std::uint64_t& snapshotCopyMicroseconds,
    std::uint64_t& textureUpdateMicroseconds)
{
    if (mapTextureCache.texture != 0 &&
        getOccupancyMapRevision() == mapTextureCache.revision)
        return;

    const auto snapshotStart = std::chrono::steady_clock::now();
    const OccupancyMapRegionSnapshot snapshot =
        getOccupancyMapRegionSnapshot(
            mapTextureCache.revision,
            mapTextureCache.height,
            mapTextureCache.width);
    const auto snapshotEnd = std::chrono::steady_clock::now();
    snapshotCopyMicroseconds =
        static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                snapshotEnd - snapshotStart).count());

    if (!std::isfinite(snapshot.grid.passo) || snapshot.grid.passo <= 0.0f)
        return;

    mapTextureCache.revision = snapshot.revision;
    mapTextureCache.origin = snapshot.grid.inicio;
    mapTextureCache.cellSize = snapshot.grid.passo;
    mapTextureCache.width = snapshot.mapColumns;
    mapTextureCache.height = snapshot.mapRows;
    if (!snapshot.hasChanges || snapshot.values.empty())
        return;

    const auto textureUpdateStart = std::chrono::steady_clock::now();
    const int rows = snapshot.fullMap ? snapshot.mapRows : snapshot.rows;
    const int columns =
        snapshot.fullMap ? snapshot.mapColumns : snapshot.columns;
    std::vector<std::uint8_t> pixels;
    pixels.reserve(snapshot.values.size());
    for (const float rawValue : snapshot.values)
    {
        const float mapValue = std::isfinite(rawValue)
            ? (rawValue >= 1.0f ? rawValue / 15.0f : rawValue)
            : 0.0f;
        const float intensity = std::clamp(1.0f - mapValue, 0.0f, 1.0f);
        pixels.push_back(
            static_cast<std::uint8_t>(std::lround(intensity * 255.0f)));
    }

    if (mapTextureCache.texture == 0)
        glGenTextures(1, &mapTextureCache.texture);
    glBindTexture(GL_TEXTURE_2D, mapTextureCache.texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (snapshot.fullMap)
    {
        glTexImage2D(
            GL_TEXTURE_2D, 0, GL_LUMINANCE,
            snapshot.mapColumns, snapshot.mapRows, 0,
            GL_LUMINANCE, GL_UNSIGNED_BYTE, pixels.data());
    }
    else
    {
        glTexSubImage2D(
            GL_TEXTURE_2D, 0,
            snapshot.columnOffset, snapshot.rowOffset, columns, rows,
            GL_LUMINANCE, GL_UNSIGNED_BYTE, pixels.data());
    }

    textureUpdateMicroseconds =
        static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - textureUpdateStart).count());
}

void drawMapTexture()
{
    if (mapTextureCache.texture == 0)
        return;

    const float left = mapTextureCache.origin;
    const float bottom = mapTextureCache.origin;
    const float right = left + mapTextureCache.width * mapTextureCache.cellSize;
    const float top = bottom + mapTextureCache.height * mapTextureCache.cellSize;
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, mapTextureCache.texture);
    glColor3f(1.0f, 1.0f, 1.0f);
    glBegin(GL_QUADS);
    glTexCoord2f(0.0f, 0.0f);
    glVertex2f(left, bottom);
    glTexCoord2f(1.0f, 0.0f);
    glVertex2f(right, bottom);
    glTexCoord2f(1.0f, 1.0f);
    glVertex2f(right, top);
    glTexCoord2f(0.0f, 1.0f);
    glVertex2f(left, top);
    glEnd();
    glDisable(GL_TEXTURE_2D);
}

MapViewport activeDragViewport{};
bool isDraggingMap = false;
double lastDragCursorX = 0.0;
double lastDragCursorY = 0.0;

bool mapViewportAt(
    int cursorX,
    int cursorY,
    int framebufferWidth,
    int framebufferHeight,
    MapViewport& viewport)
{
    const GraphicsLayout layout =
        graphicsLayout(framebufferWidth, framebufferHeight);
    if (cursorX >= 0 && cursorX < layout.graphWidth)
    {
        viewport = {&graphMapCamera, 0, 0, layout.graphWidth, framebufferHeight};
        return true;
    }

    if (cursorX >= layout.graphWidth && cursorX < framebufferWidth &&
        cursorY >= layout.infoHeight + layout.graphOnlyHeight)
    {
        viewport = {
            &mainMapCamera,
            layout.graphWidth,
            layout.infoHeight + layout.graphOnlyHeight,
            layout.sideWidth,
            layout.mapHeight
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

void mapCameraMouseCallback(
    GLFWwindow* window, int button, int action, int)
{
    if (button == GLFW_MOUSE_BUTTON_MIDDLE && action == GLFW_PRESS)
    {
        resetMapCameraUnderCursor(window);
        return;
    }

    if (button != GLFW_MOUSE_BUTTON_RIGHT)
        return;

    if (action == GLFW_RELEASE)
    {
        isDraggingMap = false;
        return;
    }

    MapViewport viewport{};
    double localX = 0.0;
    double localY = 0.0;
    if (action == GLFW_PRESS &&
        cursorViewport(window, viewport, localX, localY) &&
        viewport.camera->initialized)
    {
        activeDragViewport = viewport;
        isDraggingMap = true;
        glfwGetCursorPos(window, &lastDragCursorX, &lastDragCursorY);
    }
}

void mapCameraCursorCallback(GLFWwindow* window, double cursorX, double cursorY)
{
    if (!isDraggingMap ||
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) != GLFW_PRESS)
        return;

    int windowWidth = 0;
    int windowHeight = 0;
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    if (windowWidth <= 0 || windowHeight <= 0 ||
        framebufferWidth <= 0 || framebufferHeight <= 0 ||
        activeDragViewport.height <= 0)
        return;

    const double deltaX =
        (cursorX - lastDragCursorX) * framebufferWidth / windowWidth;
    const double deltaY =
        (cursorY - lastDragCursorY) * framebufferHeight / windowHeight;
    lastDragCursorX = cursorX;
    lastDragCursorY = cursorY;

    CameraBounds& camera = *activeDragViewport.camera;
    const float worldUnitsPerPixel =
        2.0f * camera.halfHeight / activeDragViewport.height;
    camera.panX -= static_cast<float>(deltaX) * worldUnitsPerPixel;
    camera.panY += static_cast<float>(deltaY) * worldUnitsPerPixel;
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
        const std::string label = std::to_string(node.id);
        const float radiusPixels = graphNodeRadiusPixels(camera, height);
        const float availablePixels = 2.0f * radiusPixels - 4.0f;
        const int scaleForHeight =
            static_cast<int>(availablePixels / 7.0f);
        const int scaleForWidth = static_cast<int>(
            availablePixels / (6.0f * std::max<std::size_t>(label.size(), 1)));
        const int labelScale = std::clamp(
            std::min(scaleForHeight, scaleForWidth), 1, 4);
        const float labelX =
            x - 3.0f * labelScale * label.size();
        const float labelY = y - 3.5f * labelScale;
        drawText(
            labelX + labelScale, labelY - labelScale, label, labelScale);
        glColor3f(1.0f, 1.0f, 1.0f);
        drawText(labelX, labelY, label, labelScale);
        drawText(
            labelX + labelScale, labelY, label, labelScale);
        glColor3f(0.0f, 0.0f, 0.0f);
    }
}

void drawMap(const CameraBounds& camera, int x, int y, int width, int height,
             const Position& robot, const NavigationGraph& graph, bool showGraph)
{
    glViewport(x, y, width, height);
    setWorldProjection(camera, width, height);
    drawMapTexture();
    if (showGraph)
    {
        desenhaGrafo(graph, camera, height, true);
        desenhaNoRobo(graph, camera, height);
    }
    else
    {
        desenhaCampoVisao(robot);
        desenhaCaminho(caminho);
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

CameraBounds graphOverviewCamera(
    const NavigationGraph& graph, int width, int height)
{
    CameraBounds camera;
    camera.initialized = true;
    if (graph.nodes.empty())
    {
        camera.fitHalfHeight = camera.halfHeight = 0.01f;
        return camera;
    }

    camera.minX = camera.maxX = graph.nodes.front().x;
    camera.minY = camera.maxY = graph.nodes.front().y;
    for (const GraphNode& node : graph.nodes)
    {
        camera.minX = std::min(camera.minX, node.x);
        camera.maxX = std::max(camera.maxX, node.x);
        camera.minY = std::min(camera.minY, node.y);
        camera.maxY = std::max(camera.maxY, node.y);
    }

    const float aspectRatio =
        static_cast<float>(width) / std::max(height, 1);
    const float halfWidth =
        (camera.maxX - camera.minX) * 0.5f;
    const float halfHeight =
        (camera.maxY - camera.minY) * 0.5f;
    const float margin = std::max({halfWidth, halfHeight, 0.005f}) * 0.12f;
    camera.fitHalfHeight = camera.halfHeight = std::max(
        {halfHeight + margin, (halfWidth + margin) /
                                  std::max(aspectRatio, 0.1f), 0.005f});
    return camera;
}

void drawGraphOnly(
    const NavigationGraph& graph, int x, int y, int width, int height)
{
    if (width <= 0 || height <= 0)
        return;

    const CameraBounds camera = graphOverviewCamera(graph, width, height);
    glViewport(x, y, width, height);
    setWorldProjection(camera, width, height);
    const float centerX = cameraCenterX(camera);
    const float centerY = cameraCenterY(camera);
    const float halfWidth =
        camera.halfHeight * static_cast<float>(width) / height;
    glColor3f(0.94f, 0.94f, 0.94f);
    glBegin(GL_QUADS);
    glVertex2f(centerX - halfWidth, centerY - camera.halfHeight);
    glVertex2f(centerX + halfWidth, centerY - camera.halfHeight);
    glVertex2f(centerX + halfWidth, centerY + camera.halfHeight);
    glVertex2f(centerX - halfWidth, centerY + camera.halfHeight);
    glEnd();
    desenhaGrafo(graph, camera, height, false);
    desenhaNoRobo(graph, camera, height);

    glViewport(x, y, width, height);
    setScreenProjection(width, height);
    drawGraphNodeIndices(camera, graph, width, height);
    glColor3f(0.05f, 0.05f, 0.05f);
    drawText(8, height - 12, "GRAFO", 1);
}

const char* nodeTypeName(GraphNodeType type)
{
    switch (type)
    {
    case GraphNodeType::Robot: return "ROBO";
    case GraphNodeType::Frontier: return "FRONTEIRA";
    case GraphNodeType::Junction: return "JUNCAO";
    case GraphNodeType::Turn: return "CURVA";
    case GraphNodeType::Loop: return "LOOP";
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
    const int firstListRowY = height - 56;
    const int visibleRows =
        std::max(0, firstListRowY - 4) / rowHeight + 1;
    const int firstRow = std::min(
        graphRowOffset,
        std::max(0, static_cast<int>(graph.nodes.size()) - visibleRows));
    const int lastRow = std::min(
        static_cast<int>(graph.nodes.size()), firstRow + visibleRows);

    drawText(10, height - 20,
             "NOS " + std::to_string(graph.nodes.size()) +
                 " LIGACOES " + std::to_string(graph.edges.size()), 1);
    drawText(10, height - 40, "ID", 1);
    drawText(34, height - 40, "TIPO", 1);
    for (int row = firstRow; row < lastRow; ++row)
    {
        const GraphNode& node = graph.nodes[static_cast<std::size_t>(row)];
        const int textY = firstListRowY - (row - firstRow) * rowHeight;
        drawText(10, textY, std::to_string(node.id), 1);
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
                 std::to_string(
                     graph.nodes[static_cast<std::size_t>(column)].id), 1);
    }

    for (int row = firstMatrixRow; row < matrixRows; ++row)
    {
        const int cellY = matrixTop - (row - firstMatrixRow + 1) * cellSize;
        glColor3f(0.05f, 0.05f, 0.05f);
        drawText(static_cast<float>(matrixX),
                 static_cast<float>(cellY + 5),
                 std::to_string(
                     graph.nodes[static_cast<std::size_t>(row)].id), 1);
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
    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetCursorPos(window, &cursorX, &cursorY);
    glfwGetWindowSize(window, &windowWidth, &windowHeight);
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
    if (windowWidth <= 0 || windowHeight <= 0 ||
        framebufferWidth <= 0 || framebufferHeight <= 0)
        return;

    const int framebufferX = static_cast<int>(
        cursorX * framebufferWidth / windowWidth);
    const int framebufferY = framebufferHeight - static_cast<int>(
        cursorY * framebufferHeight / windowHeight);
    const GraphicsLayout layout =
        graphicsLayout(framebufferWidth, framebufferHeight);
    if (framebufferX < layout.graphWidth ||
        framebufferY >= layout.infoHeight)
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
    glfwSetMouseButtonCallback(graphicsWindow, mapCameraMouseCallback);
    glfwSetCursorPosCallback(graphicsWindow, mapCameraCursorCallback);
    glClearColor(1, 1, 1, 1);
    mainMapCamera = CameraBounds{};
    graphMapCamera = CameraBounds{};
    isDraggingMap = false;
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

    const auto frameStart = std::chrono::steady_clock::now();
    glfwMakeContextCurrent(graphicsWindow);
    const auto eventPollStart = std::chrono::steady_clock::now();
    glfwPollEvents();
    const auto eventPollEnd = std::chrono::steady_clock::now();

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
    updateCamera(graphMapCamera, posRobo,
                 static_cast<float>(layout.graphWidth) /
                     std::max(framebufferHeight, 1));
    updateCamera(mainMapCamera, posRobo,
                 static_cast<float>(layout.sideWidth) /
                     std::max(layout.mapHeight, 1));

    std::uint64_t mapSnapshotCopyMicroseconds = 0;
    std::uint64_t mapTextureUpdateMicroseconds = 0;
    updateMapTexture(
        mapSnapshotCopyMicroseconds, mapTextureUpdateMicroseconds);
    const auto graphSnapshotStart = std::chrono::steady_clock::now();
    const std::shared_ptr<const NavigationGraph> graphSnapshot =
        getNavigationGraphSnapshot();
    const auto graphSnapshotEnd = std::chrono::steady_clock::now();
    const NavigationGraph& graph = *graphSnapshot;

    glClear(GL_COLOR_BUFFER_BIT);
    const auto graphDrawStart = std::chrono::steady_clock::now();
    drawMap(graphMapCamera, 0, 0, layout.graphWidth, framebufferHeight,
            posRobo, graph, true);
    const auto graphDrawEnd = std::chrono::steady_clock::now();
    const auto mapDrawStart = std::chrono::steady_clock::now();
    drawMap(
            mainMapCamera, layout.graphWidth,
            layout.infoHeight + layout.graphOnlyHeight,
            layout.sideWidth, layout.mapHeight,
            posRobo, graph, false);
    const auto mapDrawEnd = std::chrono::steady_clock::now();
    const auto graphOverviewDrawStart = std::chrono::steady_clock::now();
    drawGraphOnly(
        graph, layout.graphWidth, layout.infoHeight,
        layout.sideWidth, layout.graphOnlyHeight);
    const auto graphOverviewDrawEnd = std::chrono::steady_clock::now();
    const auto graphInfoDrawStart = std::chrono::steady_clock::now();
    drawGraphInformation(
        graph, layout.graphWidth, 0, layout.sideWidth, layout.infoHeight);
    const auto graphInfoDrawEnd = std::chrono::steady_clock::now();

    glViewport(0, 0, framebufferWidth, framebufferHeight);
    setScreenProjection(framebufferWidth, framebufferHeight);
    glColor3f(0.35f, 0.35f, 0.35f);
    glBegin(GL_LINES);
    glVertex2f(static_cast<float>(layout.graphWidth), 0);
    glVertex2f(static_cast<float>(layout.graphWidth), static_cast<float>(framebufferHeight));
    glVertex2f(static_cast<float>(layout.graphWidth),
               static_cast<float>(layout.infoHeight));
    glVertex2f(static_cast<float>(framebufferWidth),
               static_cast<float>(layout.infoHeight));
    glVertex2f(
        static_cast<float>(layout.graphWidth),
        static_cast<float>(layout.infoHeight + layout.graphOnlyHeight));
    glVertex2f(
        static_cast<float>(framebufferWidth),
        static_cast<float>(layout.infoHeight + layout.graphOnlyHeight));
    glEnd();

    const auto swapStart = std::chrono::steady_clock::now();
    glfwSwapBuffers(graphicsWindow);
    const auto frameEnd = std::chrono::steady_clock::now();

    if (++renderedFrames % 30 == 0)
    {
        const auto microseconds = [](auto start, auto end)
        {
            return static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    end - start).count());
        };
        recordPerformanceSample(
            "render", "event_poll_us",
            microseconds(eventPollStart, eventPollEnd));
        recordPerformanceSample(
            "render", "map_snapshot_copy_us",
            mapSnapshotCopyMicroseconds);
        recordPerformanceSample(
            "render", "map_texture_update_us",
            mapTextureUpdateMicroseconds);
        recordPerformanceSample(
            "render", "graph_snapshot_us",
            microseconds(graphSnapshotStart, graphSnapshotEnd));
        recordPerformanceSample(
            "render", "graph_panel_draw_us",
            microseconds(graphDrawStart, graphDrawEnd));
        recordPerformanceSample(
            "render", "map_panel_draw_us",
            microseconds(mapDrawStart, mapDrawEnd));
        recordPerformanceSample(
            "render", "graph_overview_draw_us",
            microseconds(graphOverviewDrawStart, graphOverviewDrawEnd));
        recordPerformanceSample(
            "render", "graph_info_draw_us",
            microseconds(graphInfoDrawStart, graphInfoDrawEnd));
        recordPerformanceSample(
            "render", "swap_buffers_us",
            microseconds(swapStart, frameEnd));
        recordPerformanceSample(
            "render", "frame_total_us",
            microseconds(frameStart, frameEnd));
    }
}

void shutdownGraphicsWindow()
{
    if (graphicsWindow)
    {
        glfwMakeContextCurrent(graphicsWindow);
        if (mapTextureCache.texture != 0)
        {
            glDeleteTextures(1, &mapTextureCache.texture);
            mapTextureCache = MapTextureCache{};
        }
        glfwDestroyWindow(graphicsWindow);
        graphicsWindow = nullptr;
    }
    graphicsNativeWindow.store(0, std::memory_order_release);
    glfwTerminate();
}