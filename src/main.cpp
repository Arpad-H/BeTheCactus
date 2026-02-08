#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <chrono>
#include <iostream>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "Application.h"
#include "ARAPModel.h"
#include "EigenARAPModel.h"
#include "AEARAPModel.h"
#include "SRARAPDeformer.h"
#include "FreeImage.h"
#include "UIManager.h"
#include "Shaders/PhongShader.h"
#include "Shaders/ConstantShader.h"
#include "Camera.h"
#include <vector>
#include <string>
#include <cmath>
#include <iomanip>
#include <variant>
#include <filesystem>

struct EvaluationMetrics {
    double diagonalLength = 0.0;
    double rmse = 0.0;
    double maxError = 0.0;
    double relativeError = 0.0;
    double executionTime = 0.0;
    double volumePreservation = 0.0;
    double isometricError = 0.0;
    double conformalError = 0.0;
};

#define ASSET_DIRECTORY "../assets/"

// Settings

const unsigned int SCR_WIDTH = 1929;

const unsigned int SCR_HEIGHT = 1080;

//for postprocessing
float rectangleVertices[] =
{
    // Coords    // texCoords
    -1.0f, 1.0f, 0.0f, 1.0f,
    -1.0f, -1.0f, 0.0f, 0.0f,
    1.0f, -1.0f, 1.0f, 0.0f,

    -1.0f, 1.0f, 0.0f, 1.0f,
    1.0f, -1.0f, 1.0f, 0.0f,
    1.0f, 1.0f, 1.0f, 1.0f
};
unsigned int msaa_samples = 4;

Application* g_App = nullptr;

auto lastFrameTime = std::chrono::high_resolution_clock::now();

void framebuffer_size_callback(GLFWwindow *window, int width, int height);

void processInput(GLFWwindow *window);

void configureImGuiStyle();
void renderUI();

void saveScreenshot(const char* filename, int width, int height) {
    BYTE* pixels = new BYTE[3 * width * height];
    glReadPixels(0, 0, width, height, GL_BGR, GL_UNSIGNED_BYTE, pixels);

    FIBITMAP* image = FreeImage_ConvertFromRawBits(pixels, width, height, 3 * width, 24, 0x0000FF, 0xFF0000, 0x00FF00, false);
    FreeImage_Save(FIF_PNG, image, filename, 0);

    FreeImage_Unload(image);
    delete[] pixels;
}

double calculateMeshVolume(std::unique_ptr<Model>& model) {
    double totalVolume = 0.0;
    int faceCount = model->getTriangleCount(); 
    for (int i = 0; i < faceCount; ++i) {
        auto face = model->getTriangle(i); 
        Vector v0 = model->getVertex(face.x);
        Vector v1 = model->getVertex(face.y);
        Vector v2 = model->getVertex(face.z);
        totalVolume += (v0.X * (v1.Y * v2.Z - v1.Z * v2.Y) -
                        v0.Y * (v1.X * v2.Z - v1.Z * v2.X) +
                        v0.Z * (v1.X * v2.Y - v1.Y * v2.X)) / 6.0;
    }
    return std::abs(totalVolume);
}

template<typename T, typename R>
double calculateIsometricDistortion(T& current, R& reference) {
    double totalDistortion = 0.0;
    int edgeCount = 0;
    const float epsilon = 1e-8f;  
    
    for (int i = 0; i < current->getTriangleCount(); ++i) {
        auto f = current->getTriangle(i);
        int indices[3][2] = {{f.x, f.y}, {f.y, f.z}, {f.z, f.x}};
        for(auto& edge : indices) {
            float l_curr = (current->getVertex(edge[0]) - current->getVertex(edge[1])).length();
            float l_ref  = (reference->getVertex(edge[0]) - reference->getVertex(edge[1])).length();
            
            if (l_ref < epsilon) {
                continue;
            }
            
            totalDistortion += std::abs((l_curr / l_ref) - 1.0);
            edgeCount++;
        }
    }
    
    if (edgeCount == 0) {
        return 0.0; 
    }
    
    return totalDistortion / edgeCount;
}

template<typename T, typename R>
double calculateConformalDistortion(T& current, R& reference) {
    auto getAngle = [](Vector a, Vector b, Vector c) {
        Vector ab = (b - a);
        Vector ac = (c - a);
        return std::acos(std::max(-1.0f, std::min(1.0f, (ab.dot(ac)) / (ab.length() * ac.length()))));
    };

    double totalAngleDiff = 0.0;
    int angleCount = 0;
    for (int i = 0; i < current->getTriangleCount(); ++i) {
        auto f = current->getTriangle(i);
        int idx[3] = {f.x, f.y, f.z};
        for(int j=0; j<3; ++j) {
            float ang_curr = getAngle(current->getVertex(idx[j]), current->getVertex(idx[(j+1)%3]), current->getVertex(idx[(j+2)%3]));
            float ang_ref  = getAngle(reference->getVertex(idx[j]), reference->getVertex(idx[(j+1)%3]), reference->getVertex(idx[(j+2)%3]));
            totalAngleDiff += std::abs(ang_curr - ang_ref);
            angleCount++;
        }
    }
    return totalAngleDiff * (180.0 / 3.14159) / angleCount; 
}

std::unique_ptr<Model> CreateModel(const std::string& type, const char* path) {
    if (type == "arap")   return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "eigen")  return std::make_unique<EigenARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "ae")     return std::make_unique<AEARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "sr")     return std::make_unique<SRARAPDeformer>(path, false, Vector(1, 1, 1));
    
    std::cout << "Unknown model type: " << type << ". Defaulting to ARAP." << std::endl;
    return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
}

EvaluationMetrics evaluateSingleModel(GLFWwindow* window, const std::string& modelType, const std::string& modelPath, bool compare_gt) {
    EvaluationMetrics metrics;
    
    std::unique_ptr<Model> refModel;
    
    if (compare_gt) {
        refModel = CreateModel("arap", modelPath.c_str());
    } else {
        refModel = CreateModel(modelType, modelPath.c_str());
    }
    std::unique_ptr<Model> testModel = CreateModel(modelType, modelPath.c_str());

    int vCount = refModel->getVertexCount();

    float minY = 1e9f;
    float maxY = -1e9f;
    int topVertexIdx = -1;

    for (int i = 0; i < vCount; ++i) {
        Vector v = refModel->getVertex(i);
        if (v.Y < minY) minY = v.Y;
        if (v.Y > maxY) {
            maxY = v.Y;
            topVertexIdx = i;
        }
    }

    float height = maxY - minY;
    float anchorThreshold = minY + height * 0.1f;
    std::vector<int> anchors;

    for (int i = 0; i < vCount; ++i) {
        Vector v = refModel->getVertex(i);
        if (v.Y <= anchorThreshold) {
            anchors.push_back(i);
        }
    }

    for (int idx : anchors) {
        refModel->selectVertex(idx);
        testModel->selectVertex(idx);
    }

    Vector startPos = refModel->getVertex(topVertexIdx);
    Vector targetPos = startPos + Vector(2.0f, -1.0f, 2.0f);

    if (compare_gt) 
        refModel->deformWithARAP(topVertexIdx, targetPos);

    auto start = std::chrono::high_resolution_clock::now();
    testModel->deformWithARAP(topVertexIdx, targetPos);
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double, std::milli> duration = end - start;
    metrics.executionTime = duration.count();

    double volRef  = calculateMeshVolume(refModel);
    double volTest = calculateMeshVolume(testModel);
    metrics.volumePreservation = (volTest / volRef) * 100.0;

    metrics.isometricError = calculateIsometricDistortion(testModel, refModel);
    metrics.conformalError = calculateConformalDistortion(testModel, refModel);

    Vector minBound( 1e30f,  1e30f,  1e30f);
    Vector maxBound(-1e30f, -1e30f, -1e30f);

    double totalErrorSq = 0.0;
    double maxError = 0.0;

    for (int i = 0; i < vCount; ++i) {
        Vector vRef = refModel->getVertex(i);
        Vector vTest = testModel->getVertex(i);
        
        minBound.X = std::min(minBound.X, vRef.X);
        minBound.Y = std::min(minBound.Y, vRef.Y);
        minBound.Z = std::min(minBound.Z, vRef.Z);
        maxBound.X = std::max(maxBound.X, vRef.X);
        maxBound.Y = std::max(maxBound.Y, vRef.Y);
        maxBound.Z = std::max(maxBound.Z, vRef.Z);

        float dist = (vRef - vTest).length(); 
        totalErrorSq += (double)dist * dist;
        if (dist > maxError) {
            maxError = dist;
        }
    }

    double mse = totalErrorSq / vCount;
    metrics.rmse = std::sqrt(mse);
    metrics.maxError = maxError;

    Vector diagonalVec = maxBound - minBound;
    metrics.diagonalLength = diagonalVec.length();
    metrics.relativeError = (metrics.rmse / metrics.diagonalLength) * 100.0;

    return metrics;
}

void runEvaluation(GLFWwindow* window, std::string modelType, std::string modelPathArg, bool compare_gt = true) {
    std::string assetDir = std::string(ASSET_DIRECTORY);
    
    std::vector<std::string> objFiles;
    for (const auto& entry : std::filesystem::directory_iterator(assetDir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".obj") {
            objFiles.push_back(entry.path().string());
        }
    }

    if (objFiles.empty()) {
        std::cout << "No .obj files found in " << assetDir << std::endl;
        return;
    }

    std::cout << "Found " << objFiles.size() << " .obj files for evaluation\n" << std::endl;

    // Accumulators for mean calculation
    double sumDiagonal = 0.0, sumRMSE = 0.0, sumMaxError = 0.0, sumRelError = 0.0;
    double sumExecTime = 0.0, sumVolPres = 0.0, sumIsoError = 0.0, sumConfError = 0.0;
    int modelCount = 0;

    for (const auto& modelPath : objFiles) {
        std::cout << "Evaluating: " << modelPath << std::endl;
        
        try {
            EvaluationMetrics m = evaluateSingleModel(window, modelType, modelPath, compare_gt);
            
            std::cout << "  Diagonal: " << m.diagonalLength << ", RMSE: " << m.rmse 
                      << ", Relative Error: " << m.relativeError << "%" << std::endl;

            sumDiagonal += m.diagonalLength;
            sumRMSE += m.rmse;
            sumMaxError += m.maxError;
            sumRelError += m.relativeError;
            sumExecTime += m.executionTime;
            sumVolPres += m.volumePreservation;
            sumIsoError += m.isometricError;
            sumConfError += m.conformalError;
            modelCount++;
        } catch (const std::exception& e) {
            std::cout << "  Error processing: " << e.what() << std::endl;
        }
    }

    if (modelCount == 0) {
        std::cout << "No models were successfully evaluated." << std::endl;
        return;
    }

    double meanDiagonal = sumDiagonal / modelCount;
    double meanRMSE = sumRMSE / modelCount;
    double meanMaxError = sumMaxError / modelCount;
    double meanRelError = sumRelError / modelCount;
    double meanExecTime = sumExecTime / modelCount;
    double meanVolPres = sumVolPres / modelCount;
    double meanIsoError = sumIsoError / modelCount;
    double meanConfError = sumConfError / modelCount;

    std::cout << "\n========================================" << std::endl;
    std::cout << "MEAN EVALUATION RESULTS (" << modelCount << " models)" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Mean Model Diagonal: " << meanDiagonal << std::endl;
    std::cout << "Mean RMSE:           " << std::fixed << std::setprecision(6) << meanRMSE << std::endl;
    std::cout << "Mean Max Error:      " << meanMaxError << std::endl;
    std::cout << "Mean Relative Error: " << meanRelError << "%" << std::endl;

    if (!compare_gt) {
        std::cout << "\n--- Mean ARAP Evaluation ---" << std::endl;
        std::cout << "Mean Execution Time:     " << meanExecTime << " ms" << std::endl;
        std::cout << "Mean Volume Preservation: " << std::fixed << std::setprecision(2) << meanVolPres << "%" << std::endl;
        std::cout << "Mean Isometric Error:     " << std::setprecision(6) << meanIsoError << " (avg scale drift)" << std::endl;
        std::cout << "Mean Conformal Error:     " << meanConfError << " degrees (avg angle drift)" << std::endl;
    }
    std::cout << "========================================\n" << std::endl;
}

int main(int argc, char** argv) {
    FreeImage_Initialise();
    // create window
    if (!glfwInit()) {
        fprintf(stderr, "ERROR: could not start GLFW3\n");
        return 1;
    }

    glfwWindowHint(GLFW_SAMPLES, msaa_samples); // Request 4x MSAA

    GLFWwindow *window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "ARAP-Visualizer", NULL, NULL);
    if (window == NULL) {
        std::cout << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

    glewExperimental = GL_TRUE;
    glewInit();

    // Create Frame Buffer Object for the scene to render to
    GLuint sceneFBO;
    glGenFramebuffers(1, &sceneFBO);
    glBindFramebuffer(GL_FRAMEBUFFER, sceneFBO);
    // Create Framebuffer Texture for the scene
    GLuint sceneTexture;
    glGenTextures(1, &sceneTexture);
    glBindTexture(GL_TEXTURE_2D, sceneTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, SCR_WIDTH, SCR_HEIGHT, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
    // glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, msaa_samples, GL_RGB, WindowWidth, WindowHeight,GL_TRUE);
    //not needed with multisampling just leave it here incase
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    GLenum Error = glGetError();
    std::cout << "Error: " << Error << std::endl;
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, sceneTexture, 0);

    std::string selectedType = "arap"; 
    bool isEvalMode = false;
    bool noGT = false;
    std::string modelPathIn = "";
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--eval") {
            isEvalMode = true;
        } else if (arg == "--no-gt") {
            noGT = true;
        } else if (arg == "sr" || arg == "arap" || arg == "eigen" || arg == "ae") {
            selectedType = arg;
        } else {
            modelPathIn = arg;
        }
    }


    if (isEvalMode) {
        runEvaluation(window, selectedType, modelPathIn, !noGT);
        glfwTerminate();
        return 0;
    }

    Application App(window, selectedType);
    App.start();
    g_App = &App;


    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    configureImGuiStyle();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 410");

    while (!glfwWindowShouldClose(window)) {
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Input
        glfwPollEvents();
        processInput(window);

        auto currentTime = std::chrono::high_resolution_clock::now();
        float deltaTime = std::chrono::duration<float>(currentTime - lastFrameTime).count();
        lastFrameTime = currentTime;
        App.update(deltaTime);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glClearColor(0, 0, 0, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        /////////////////////
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        App.draw();

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }
    App.end();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwTerminate();
    return 0;
}

// Process all input
void processInput(GLFWwindow *window) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    if (g_App && glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS) {
        g_App->resetARAPModel();
    }
}

// Called whenever the window size changes
void framebuffer_size_callback(GLFWwindow *window, int width, int height) {
    // Set the rendering viewport to the new window dimensions
    glViewport(0, 0, width, height);
}

void configureImGuiStyle() {
    // ImGuiIO& io = ImGui::GetIO(); (void)io;
    // ImGui::StyleColorsDark();
    // ImGuiStyle& style = ImGui::GetStyle();
    // ImVec4* colors = style.Colors;
    // colors[ImGuiCol_WindowBg] = ImVec4(0.1f, 0.1f, 0.1f, 0.00f);
    // style.Colors[ImGuiCol_Button] = ImVec4(0.1f, 0.1f, 0.1f, 1.0f);
    // style.Colors[ImGuiCol_Border] = ImVec4(1, 1, 1, 0.7f);
    // style.FrameBorderSize = 2.0f;
    // style.FramePadding = ImVec2(50.0f, 25.0f);
}

void renderUI() {
    ImGui::Begin("Shading Model");
    ImGui::End();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}