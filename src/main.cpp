#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <chrono>
#include <iostream>
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "Application.h"
#include "Bench.h"
#include "GameRun.h"
#include "MeshTools.h"
#include "Metrics.h"
#include "ModelFactory.h"
#include "MocopiTools.h"
#include "Playback.h"
#include "Study.h"
#include "UIManager.h"
#include "WallLevel.h"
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
#include <sstream>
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
    std::vector<std::string> variants;  // those named on the command line
    bool isEvalMode = false;
    bool isBenchMode = false;
    bool isPlayMode = false;
    EvalOptions evalOptions;
    BenchOptions benchOptions;
    PlaybackOptions playOptions;
    MeshToolOptions meshOptions;  // --mesh: check, simplify, turn, scale and save a character mesh
    std::string guiClip;  // --bvh: the window opens with the mesh driven by this clip (.bvh, or a recorded stream .mcap)
    // mocopi's live stream: --live listens in the window; --mocopi-record and --mocopi-check run headless
    bool live = false;
    std::string liveRecording;          // --record: with --live, record the session to <base>.mcap and <base>.csv
    std::string mocopiCheck;
    MocopiRecordOptions recordOptions;  // also --live's port and address
    std::string study;                  // --study: the window opens with this study, for --participant
    int participant = 0;
    std::string studyOrders;            // --study-orders: print who plays what in which order
    int participants = 0;
    const std::vector<std::string> args = utf8Arguments(argc, argv);
    for (int i = 1; i < argc; ++i) {
        const std::string& arg = args[i];
        if (arg == "--live") {
            live = true;
        } else if (arg == "--record" && i + 1 < argc) {
            liveRecording = args[++i];
        } else if (arg == "--mocopi-record" && i + 1 < argc) {
            recordOptions.path = args[++i];
        } else if (arg == "--mocopi-check" && i + 1 < argc) {
            mocopiCheck = args[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            recordOptions.port = std::atoi(args[++i].c_str());
        } else if (arg == "--bind" && i + 1 < argc) {
            recordOptions.address = args[++i];
        } else if (arg == "--seconds" && i + 1 < argc) {
            recordOptions.seconds = std::atof(args[++i].c_str());
        } else if (arg == "--wait" && i + 1 < argc) {
            recordOptions.wait = std::atof(args[++i].c_str());
        } else if (arg == "--mesh" && i + 1 < argc) {
            meshOptions.input = args[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            meshOptions.output = args[++i];
        } else if (arg == "--decimate" && i + 1 < argc) {
            meshOptions.vertices = std::max(4, std::atoi(args[++i].c_str()));
        } else if (arg == "--remesh" && i + 1 < argc) {
            meshOptions.remesh = std::max(8, std::atoi(args[++i].c_str()));
        } else if (arg == "--turn" && i + 1 < argc) {
            meshOptions.turn = static_cast<float>(std::atof(args[++i].c_str()));
        } else if (arg == "--height" && i + 1 < argc) {
            meshOptions.height = static_cast<float>(std::atof(args[++i].c_str()));
        } else if (arg == "--eval") {
            isEvalMode = true;
        } else if (arg == "--bench") {
            isBenchMode = true;
        } else if (arg == "--play" && i + 1 < argc) {
            isPlayMode = true;
            playOptions.clip = args[++i];
        } else if (arg == "--bvh" && i + 1 < argc) {
            guiClip = args[++i];
        } else if (arg == "--game" && i + 1 < argc) {
            playOptions.level = args[++i];
        } else if (arg == "--holes" && i + 1 < argc) {
            playOptions.holes = args[++i];
            if (!IsModelType(playOptions.holes)) {
                std::cerr << "--holes must be eigen, sr, ae, arap or lbs" << std::endl;
                return 1;
            }
        } else if (arg == "--log" && i + 1 < argc) {
            playOptions.logFolder = args[++i];
        } else if (arg == "--study" && i + 1 < argc) {
            study = args[++i];
        } else if (arg == "--participant" && i + 1 < argc) {
            participant = std::atoi(args[++i].c_str());
        } else if (arg == "--study-orders" && i + 1 < argc) {
            studyOrders = args[++i];
        } else if (arg == "--participants" && i + 1 < argc) {
            participants = std::clamp(std::atoi(args[++i].c_str()), 0, 10000);
        } else if (arg == "--wall-images" && i + 1 < argc) {
            playOptions.imageDir = args[++i];
        } else if (arg == "--film" && i + 1 < argc) {
            playOptions.filmDir = args[++i];
        } else if (arg == "--film-every" && i + 1 < argc) {
            playOptions.filmEvery = std::max(1, std::atoi(args[++i].c_str()));
        } else if (arg == "--film-size" && i + 1 < argc) {
            int width = 0, height = 0;
            if (std::sscanf(args[++i].c_str(), "%dx%d", &width, &height) != 2 || width < 16 || height < 16 || width > 8192 || height > 8192) {
                std::cerr << "--film-size must look like 1280x720" << std::endl;
                return 1;
            }
            playOptions.filmWidth = width;
            playOptions.filmHeight = height;
        } else if (arg == "--frames" && i + 1 < argc) {
            const int frames = std::atoi(args[++i].c_str());
            benchOptions.frames = std::max(2, frames);
            playOptions.frames = std::max(1, frames);
        } else if (arg == "--csv" && i + 1 < argc) {
            playOptions.csvPath = args[++i];
        } else if (arg == "--binding" && i + 1 < argc) {
            playOptions.bindingPath = args[++i];
        } else if (arg == "--obj-frames" && i + 1 < argc) {
            std::stringstream list(args[++i]);
            std::string item;
            while (std::getline(list, item, ','))
                if (!item.empty()) playOptions.objFrames.push_back(std::atoi(item.c_str()));
        } else if (arg == "--obj-dir" && i + 1 < argc) {
            playOptions.objDir = args[++i];
        } else if (arg == "--save-binding" && i + 1 < argc) {
            playOptions.saveBindingPath = args[++i];
        } else if (arg == "--mapping" && i + 1 < argc) {
            playOptions.mapping = args[++i];
            if (playOptions.mapping != "mirror" && playOptions.mapping != "anatomical") {
                std::cerr << "--mapping must be mirror or anatomical" << std::endl;
                return 1;
            }
        } else if (arg == "--scale" && i + 1 < argc) {
            playOptions.scale = static_cast<float>(std::atof(args[++i].c_str()));
        } else if (arg == "--follow-turns") {
            playOptions.followTurns = true;
        } else if (arg.size() > 4 && arg.compare(arg.size() - 4, 4, ".obj") == 0) {
            benchOptions.meshes.push_back(arg);
        } else if (arg == "--no-gt") {
            evalOptions.compareGT = false;
        } else if (arg == "--iters" && i + 1 < argc) {
            evalOptions.iterations = std::max(1, std::atoi(args[++i].c_str()));
            playOptions.iterations = evalOptions.iterations;
        } else if (arg == "--repeats" && i + 1 < argc) {
            evalOptions.repeats = std::max(1, std::atoi(args[++i].c_str()));
        } else if (IsModelType(arg)) {
            if (std::find(variants.begin(), variants.end(), arg) == variants.end()) variants.push_back(arg);
        } else {
            std::cerr << "Ignoring unknown argument: " << arg << std::endl;
        }
    }
    if (!variants.empty()) {  // --play and --bench run several; everything else takes one
        selectedType = variants.front();
        benchOptions.variants = variants;
        playOptions.variants = variants;
        if (variants.size() > 1 && !isPlayMode && !isBenchMode)
            std::cerr << "Only --play and --bench take several variants; using " << selectedType << std::endl;
    }
    std::string windowMesh;  // without --bench, --play or --eval, a mesh argument opens in the window
    if (isPlayMode && !benchOptions.meshes.empty()) {
        playOptions.mesh = benchOptions.meshes.front();
        if (benchOptions.meshes.size() > 1) std::cerr << "--play uses one mesh: " << playOptions.mesh << std::endl;
    } else if (isEvalMode && !benchOptions.meshes.empty()) {
        std::cerr << "Ignoring the mesh arguments: --eval uses every mesh in the assets folder" << std::endl;
    } else if (!isBenchMode && !benchOptions.meshes.empty()) {
        windowMesh = benchOptions.meshes.front();
        if (benchOptions.meshes.size() > 1) std::cerr << "The window opens one mesh: " << windowMesh << std::endl;
    }

    // the mocopi tools and the study's orders need no window
    if (!recordOptions.path.empty()) return runMocopiRecord(recordOptions);
    if (!mocopiCheck.empty()) return runMocopiCheck(mocopiCheck, guiClip);
    if (!studyOrders.empty()) return printStudyOrders(studyOrders, participants);
    if (!study.empty() && participant < 1) {
        std::cerr << "--study needs the participant's number: --participant 1, 2, ..." << std::endl;
        return 1;
    }

    // create window
    if (!glfwInit()) {
        fprintf(stderr, "ERROR: could not start GLFW3\n");
        return 1;
    }

    glfwWindowHint(GLFW_SAMPLES, msaa_samples); // Request 4x MSAA
    // The evaluation, the benchmark, the playback and the mesh tool only need an OpenGL context (the
    // models own GPU buffers), not a visible window.
    const bool isMeshMode = !meshOptions.input.empty();
    const bool headless = isEvalMode || isBenchMode || isPlayMode || isMeshMode;
    if (headless) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);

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

    if (headless) {
        int exitCode = 0;
        if (isEvalMode) runEvaluation(selectedType, evalOptions);
        if (isBenchMode) runBenchmark(benchOptions);
        if (isPlayMode) exitCode = playOptions.level.empty() ? runPlayback(playOptions) : runGame(playOptions);
        if (isMeshMode) exitCode = runMeshTool(meshOptions);
        glfwTerminate();
        return exitCode;
    }

    Application App(window, selectedType);
    // after the Application set its scroll callback (ImGui calls it on), before the UI loads its fonts
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 410");
    App.start();
    g_App = &App;
    if (!windowMesh.empty()) {  // with its saved binding, if there is one
        std::error_code ec;
        const std::string meshPath = ResolveMeshPath(windowMesh);
        if (std::filesystem::is_regular_file(utf8ToPath(meshPath), ec)) App.loadModel(meshPath);
        else std::cerr << "Cannot open " << windowMesh << ": there is no such file" << std::endl;
    }

    // Motion capture: the options --play takes apply to the window as well.
    {
        MocapDriver& mocap = App.mocap();
        std::string error;
        mocap.setIterationsPerFrame(playOptions.iterations);
        if (!applyDriverOptions(mocap, playOptions, error)) std::cerr << error << std::endl;
        if (!guiClip.empty() && !App.startMocap(guiClip, error))
            std::cerr << "Cannot play " << guiClip << ": " << error << std::endl;
        if (live && !mocap.startLive(recordOptions.port, error, recordOptions.address))
            std::cerr << "Cannot listen for mocopi: " << error << std::endl;
        else if (live && !liveRecording.empty() && !mocap.startLiveRecording(liveRecording, error))
            std::cerr << "Cannot record to " << liveRecording << ": " << error << std::endl;
        if (!playOptions.logFolder.empty()) {
            App.setLogFolder(playOptions.logFolder);
            App.setLogging(true);
        }
        if (!study.empty()) {
            if (!App.startStudy(resolveStudyPath(study), participant, error))
                std::cerr << "Cannot start the study " << study << ": " << error << std::endl;
        } else if (!playOptions.level.empty() && !App.startGame(resolveLevelPath(playOptions.level), error)) {
            std::cerr << "Cannot play the level " << playOptions.level << ": " << error << std::endl;
        }
    }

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
        App.mocap().framePresented();  // the latency of a live frame ends here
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
    // Keys typed into a text field (a clip or binding path) belong to that field.
    const bool typing = ImGui::GetIO().WantTextInput;
    // Esc ends a running wall game first; pressed again, it closes the window. In a study it only ends the round.
    static bool escapeWasDown = false;
    const bool escapeDown = glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS;
    if (!typing && escapeDown && !escapeWasDown) {
        if (g_App && g_App->game().phase() != WallGame::Phase::Off) g_App->stopGame();
        else if (!g_App || !g_App->study()) glfwSetWindowShouldClose(window, true);
    }
    escapeWasDown = escapeDown;

    // 'r' resets the model once per key press (not on every frame while the key is held)
    static bool resetKeyWasDown = false;
    const bool resetKeyDown = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;
    if (g_App && !g_App->study() && !typing && resetKeyDown && !resetKeyWasDown) {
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