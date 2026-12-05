#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <chrono>
#include <iostream>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "Application.h"
#include "Bench.h"
#include "ModelFactory.h"
#include "UIManager.h"
#include "Shaders/PhongShader.h"
#include "Shaders/ConstantShader.h"
#include "Camera.h"
#include "DeformableModel.h"
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <vector>
#include <string>
#include <cmath>
#include <iomanip>
#include <filesystem>
#include "AssetPath.h"

struct EvaluationMetrics {
    double diagonalLength = 0.0;
    double rmse = 0.0;            // vs the reference: rest pose (--no-gt) or libigl ARAP
    double maxError = 0.0;
    double relativeError = 0.0;
    double setupTime = 0.0;       // build + factorize the system (once per constraint set)
    double solveTime = 0.0;       // the iterations of one deformation (median over repeats)
    double executionTime = 0.0;   // setup + solve; excludes the GPU upload
    double volumePreservation = 0.0;
    double isometricError = 0.0;
    double conformalError = 0.0;
    int anchorCount = 0;          // locked solver vertices
};

struct EvalOptions {
    bool compareGT = true;  // compare with libigl ARAP under the same constraints (otherwise: rest pose)
    int iterations = 10;    // the same iteration count for every variant
    int repeats = 3;        // deformations per mesh for the timing (median)
};

// Settings

const unsigned int SCR_WIDTH = 1920;

const unsigned int SCR_HEIGHT = 1080;

unsigned int msaa_samples = 4;

Application* g_App = nullptr;

auto lastFrameTime = std::chrono::high_resolution_clock::now();

void framebuffer_size_callback(GLFWwindow *window, int width, int height);

void processInput(GLFWwindow *window);

// The metrics use the solver's merged vertices, so positions and triangles share one index space.
double calculateMeshVolume(const DeformableModel& model, const std::vector<Vector>& P) {
    double totalVolume = 0.0;
    int faceCount = model.getTriangleCount();
    for (int i = 0; i < faceCount; ++i) {
        auto face = model.getTriangle(i);
        const Vector& v0 = P[face.x];
        const Vector& v1 = P[face.y];
        const Vector& v2 = P[face.z];
        totalVolume += (v0.X * (v1.Y * v2.Z - v1.Z * v2.Y) -
                        v0.Y * (v1.X * v2.Z - v1.Z * v2.X) +
                        v0.Z * (v1.X * v2.Y - v1.Y * v2.X)) / 6.0;
    }
    return std::abs(totalVolume);
}

double calculateIsometricDistortion(const DeformableModel& model, const std::vector<Vector>& current, const std::vector<Vector>& reference) {
    double totalDistortion = 0.0;
    int edgeCount = 0;
    const float epsilon = 1e-8f;

    for (int i = 0; i < model.getTriangleCount(); ++i) {
        auto f = model.getTriangle(i);
        int indices[3][2] = {{f.x, f.y}, {f.y, f.z}, {f.z, f.x}};
        for (auto& edge : indices) {
            float l_curr = (current[edge[0]] - current[edge[1]]).length();
            float l_ref  = (reference[edge[0]] - reference[edge[1]]).length();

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

double calculateConformalDistortion(const DeformableModel& model, const std::vector<Vector>& current, const std::vector<Vector>& reference) {
    auto getAngle = [](Vector a, Vector b, Vector c) {
        Vector ab = (b - a);
        Vector ac = (c - a);
        return std::acos(std::max(-1.0f, std::min(1.0f, (ab.dot(ac)) / (ab.length() * ac.length()))));
    };

    double totalAngleDiff = 0.0;
    int angleCount = 0;
    for (int i = 0; i < model.getTriangleCount(); ++i) {
        auto f = model.getTriangle(i);
        int idx[3] = {f.x, f.y, f.z};
        for (int j = 0; j < 3; ++j) {
            float ang_curr = getAngle(current[idx[j]], current[idx[(j+1)%3]], current[idx[(j+2)%3]]);
            float ang_ref  = getAngle(reference[idx[j]], reference[idx[(j+1)%3]], reference[idx[(j+2)%3]]);
            totalAngleDiff += std::abs(ang_curr - ang_ref);
            angleCount++;
        }
    }
    return angleCount ? totalAngleDiff * (180.0 / 3.14159) / angleCount : 0.0;
}

EvaluationMetrics evaluateSingleModel(const std::string& modelType, const std::string& modelPath, const EvalOptions& opts) {
    EvaluationMetrics metrics;

    std::unique_ptr<DeformableModel> testModel = CreateModel(modelType, modelPath.c_str());
    testModel->setIterations(opts.iterations);

    // Anchors: every vertex in the bottom 10% of the height. Handle: the highest vertex.
    const int vCount = testModel->getVertexCount();
    float minY = 1e9f;
    float maxY = -1e9f;
    int topVertexIdx = -1;
    for (int i = 0; i < vCount; ++i) {
        Vector v = testModel->getVertex(i);
        if (v.Y < minY) minY = v.Y;
        if (v.Y > maxY) {
            maxY = v.Y;
            topVertexIdx = i;
        }
    }
    const float anchorThreshold = minY + (maxY - minY) * 0.1f;
    std::vector<int> anchors;
    for (int i = 0; i < vCount; ++i) {
        if (testModel->getVertex(i).Y <= anchorThreshold) anchors.push_back(i);
    }
    testModel->setVerticesLocked(anchors);
    metrics.anchorCount = static_cast<int>(testModel->getLockedIndices().size());

    const Vector targetPos = testModel->getVertex(topVertexIdx) + Vector(2.0f, -1.0f, 2.0f);

    // Deform from the rest pose 'repeats' times: the first call includes building the system,
    // the solve time is the median over all calls. The GPU upload is not timed.
    std::vector<double> solveTimes;
    for (int r = 0; r < std::max(1, opts.repeats); ++r) {
        testModel->resetPositions();  // keeps the constraints
        testModel->deformWithARAP(topVertexIdx, targetPos);
        const DeformableModel::SolveStats& stats = testModel->lastSolveStats();
        if (r == 0) metrics.setupTime = stats.setupMs;
        solveTimes.push_back(stats.iterateMs);
    }
    std::sort(solveTimes.begin(), solveTimes.end());
    metrics.solveTime = solveTimes[solveTimes.size() / 2];
    metrics.executionTime = metrics.setupTime + metrics.solveTime;

    const std::vector<Vector>& current = testModel->currentPositions();
    const std::vector<Vector>& rest = testModel->restPositions();

    std::unique_ptr<DeformableModel> refModel;  // keeps the reference positions alive
    const std::vector<Vector>* reference = &rest;
    if (opts.compareGT) {
        refModel = CreateModel("arap", modelPath.c_str());
        refModel->setIterations(opts.iterations);
        refModel->setVerticesLocked(anchors);
        refModel->deformWithARAP(topVertexIdx, targetPos);
        reference = &refModel->currentPositions();
    }

    metrics.volumePreservation = calculateMeshVolume(*testModel, current) / calculateMeshVolume(*testModel, rest) * 100.0;
    metrics.isometricError = calculateIsometricDistortion(*testModel, current, rest);
    metrics.conformalError = calculateConformalDistortion(*testModel, current, rest);

    Vector minBound( 1e30f,  1e30f,  1e30f);
    Vector maxBound(-1e30f, -1e30f, -1e30f);

    double totalErrorSq = 0.0;
    double maxError = 0.0;

    for (size_t i = 0; i < current.size(); ++i) {
        const Vector& vRest = rest[i];
        minBound.X = std::min(minBound.X, vRest.X);
        minBound.Y = std::min(minBound.Y, vRest.Y);
        minBound.Z = std::min(minBound.Z, vRest.Z);
        maxBound.X = std::max(maxBound.X, vRest.X);
        maxBound.Y = std::max(maxBound.Y, vRest.Y);
        maxBound.Z = std::max(maxBound.Z, vRest.Z);

        float dist = (current[i] - (*reference)[i]).length();
        totalErrorSq += (double)dist * dist;
        if (dist > maxError) {
            maxError = dist;
        }
    }

    double mse = totalErrorSq / current.size();
    metrics.rmse = std::sqrt(mse);
    metrics.maxError = maxError;

    Vector diagonalVec = maxBound - minBound;
    metrics.diagonalLength = diagonalVec.length();
    metrics.relativeError = (metrics.rmse / metrics.diagonalLength) * 100.0;

    return metrics;
}

void runEvaluation(const std::string& modelType, const EvalOptions& opts) {
    const std::string& assetDirectory = assetDir();

    std::vector<std::string> objFiles;
    for (const auto& entry : std::filesystem::directory_iterator(utf8ToPath(assetDirectory))) {
        if (entry.is_regular_file() && entry.path().extension() == ".obj") {
            objFiles.push_back(pathToUtf8(entry.path()));
        }
    }
    std::sort(objFiles.begin(), objFiles.end());

    if (objFiles.empty()) {
        std::cout << "No .obj files found in " << assetDirectory << std::endl;
        return;
    }

    std::cout << "Found " << objFiles.size() << " .obj files for evaluation\n" << std::endl;

    // Accumulators for mean calculation
    double sumDiagonal = 0.0, sumRMSE = 0.0, sumMaxError = 0.0, sumRelError = 0.0;
    double sumSetupTime = 0.0, sumSolveTime = 0.0, sumExecTime = 0.0;
    double sumVolPres = 0.0, sumIsoError = 0.0, sumConfError = 0.0;
    int modelCount = 0;

    for (const auto& modelPath : objFiles) {
        std::cout << "Evaluating: " << pathToUtf8(utf8ToPath(modelPath).filename()) << std::endl;

        try {
            EvaluationMetrics m = evaluateSingleModel(modelType, modelPath, opts);

            std::cout << "  Diagonal: " << m.diagonalLength << ", RMSE: " << m.rmse
                      << ", Relative Error: " << m.relativeError << "%"
                      << "  | anchors=" << m.anchorCount << " setup=" << m.setupTime << " ms solve=" << m.solveTime << " ms"
                      << std::endl;

            sumDiagonal += m.diagonalLength;
            sumRMSE += m.rmse;
            sumMaxError += m.maxError;
            sumRelError += m.relativeError;
            sumSetupTime += m.setupTime;
            sumSolveTime += m.solveTime;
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

    std::cout << "\n========================================" << std::endl;
    std::cout << "MEAN EVALUATION RESULTS (" << modelCount << " models)" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << "Variant: " << modelType << ", iterations: " << opts.iterations
              << ", reference: " << (opts.compareGT ? "libigl ARAP with the same constraints" : "rest pose") << std::endl;
    std::cout << "Mean Model Diagonal: " << sumDiagonal / modelCount << std::endl;
    std::cout << "Mean RMSE:           " << std::fixed << std::setprecision(6) << sumRMSE / modelCount << std::endl;
    std::cout << "Mean Max Error:      " << sumMaxError / modelCount << std::endl;
    std::cout << "Mean Relative Error: " << sumRelError / modelCount << "%" << std::endl;

    std::cout << "\n--- Mean ARAP Evaluation ---" << std::endl;
    std::cout << "Mean Setup Time:         " << sumSetupTime / modelCount << " ms (build + factorize, once per constraint set)" << std::endl;
    std::cout << "Mean Solve Time:         " << sumSolveTime / modelCount << " ms (" << opts.iterations << " iterations, median of " << std::max(1, opts.repeats) << " runs)" << std::endl;
    std::cout << "Mean Execution Time:     " << sumExecTime / modelCount << " ms (setup + solve, excludes GPU upload)" << std::endl;
    std::cout << "Mean Volume Preservation: " << std::fixed << std::setprecision(2) << sumVolPres / modelCount << "%" << std::endl;
    std::cout << "Mean Isometric Error:     " << std::setprecision(6) << sumIsoError / modelCount << " (avg scale drift)" << std::endl;
    std::cout << "Mean Conformal Error:     " << sumConfError / modelCount << " degrees (avg angle drift)" << std::endl;
    std::cout << "========================================\n" << std::endl;
}

int main(int argc, char** argv) {
    std::string selectedType = "arap";
    bool typeGiven = false;
    bool isEvalMode = false;
    bool isBenchMode = false;
    EvalOptions evalOptions;
    BenchOptions benchOptions;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--eval") {
            isEvalMode = true;
        } else if (arg == "--bench") {
            isBenchMode = true;
        } else if (arg == "--frames" && i + 1 < argc) {
            benchOptions.frames = std::max(2, std::atoi(argv[++i]));
        } else if (arg.size() > 4 && arg.compare(arg.size() - 4, 4, ".obj") == 0) {
            benchOptions.meshes.push_back(arg);
        } else if (arg == "--no-gt") {
            evalOptions.compareGT = false;
        } else if (arg == "--iters" && i + 1 < argc) {
            evalOptions.iterations = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "--repeats" && i + 1 < argc) {
            evalOptions.repeats = std::max(1, std::atoi(argv[++i]));
        } else if (arg == "sr" || arg == "arap" || arg == "eigen" || arg == "ae") {
            selectedType = arg;
            typeGiven = true;
        } else {
            std::cerr << "Ignoring unknown argument: " << arg << std::endl;
        }
    }
    if (typeGiven) benchOptions.variants = { selectedType };  // --bench runs all four unless one is named
    if (!isBenchMode && !benchOptions.meshes.empty())
        std::cerr << "Ignoring the mesh arguments: they are only used with --bench" << std::endl;

    // create window
    if (!glfwInit()) {
        fprintf(stderr, "ERROR: could not start GLFW3\n");
        return 1;
    }

    glfwWindowHint(GLFW_SAMPLES, msaa_samples); // Request 4x MSAA
    // The evaluation and the benchmark only need an OpenGL context (the models own GPU buffers),
    // not a visible window.
    if (isEvalMode || isBenchMode) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);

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

    if (isEvalMode || isBenchMode) {
        if (isEvalMode) runEvaluation(selectedType, evalOptions);
        if (isBenchMode) runBenchmark(benchOptions);
        glfwTerminate();
        return 0;
    }

    Application App(window, selectedType);
    App.start();
    g_App = &App;


    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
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

    // 'r' resets the model once per key press (not on every frame while the key is held)
    static bool resetKeyWasDown = false;
    const bool resetKeyDown = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;
    if (g_App && resetKeyDown && !resetKeyWasDown) {
        g_App->resetARAPModel();
    }
    resetKeyWasDown = resetKeyDown;
}

// Called whenever the window size changes
void framebuffer_size_callback(GLFWwindow *window, int width, int height) {
    // Set the rendering viewport to the new window dimensions
    glViewport(0, 0, width, height);
    // Keep the camera's projection and the picking/box-selection coordinates in sync
    if (g_App) g_App->onWindowResize();
}