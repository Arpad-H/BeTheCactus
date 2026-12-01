#pragma once
#include "Model.h"
#include "Vector.h"
#include <vector>
#include "Ray.h"
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

bool intersectRayWPlane(const Ray& ray, const Vector& planePoint, const Vector& planeNormal, Vector& outIntersection);

class AEARAPModel : public Model {
public:
    AEARAPModel(const char* ModelFile, bool FitSize, Vector initScale);
    virtual ~AEARAPModel();

    const std::vector<int> &getLockedIndices() const;

    void selectVertex(int index);

    void setVertexMovable(int index);

    void setVertexLocked(int index);

    void deselectVertex(int index);
    void clearSelection();
    bool isSelected(int index) const;
    bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos);
    bool dragVertex(const Ray& ray, const Ray& ray2, float maxDistance);
    bool intersectRayWPlane(const Ray &ray, const Vector &planePoint, const Vector &planeNormal, Vector &outIntersection);

    const std::vector<int> &getMovableIndices() const;

    void deformWithARAP(int handleIndex, const Vector& handleTarget);
    Vector getVertex(int index) const;
    void updateMesh();
    void resetVertices();
    void finishDragging();

    int getVertexCount() const;
    void setMaxIterations(int iterations) { m_maxIterations = iterations; }
    int getMaxIterations() const { return m_maxIterations; }

    Eigen::MatrixXf& getVertexPositions();
    int getTriangleCount() const { 
        return (int)m_CleanIndices.size() / 3; 
    }

    Triangle getTriangle(int index) const {
        return { 
            (int)m_CleanIndices[index * 3], 
            (int)m_CleanIndices[index * 3 + 1], 
            (int)m_CleanIndices[index * 3 + 2] 
        };
    }

private:
    void initializeARAP();
    void mergeDuplicateVertices();
    void initializeFixedVertices();
    
    std::vector<Eigen::Triplet<float>> computeARAPWeights() const;
    float computeCotan(const Vector& u, const Vector& v) const;
    void updateGlobalMatrix();
    void computeLocalStep();
    void computeGlobalStep();
    
    bool isSelectedClean(int cleanIndex) const;
    bool isFixedClean(int cleanIndex) const;

    bool isDragging;

    int m_maxIterations = 1;

    std::vector<Vector> m_CurrentVertices;
    std::vector<Vector> m_OriginalVertices;

    std::vector<Vector> m_CleanVertices;  
    std::vector<Vector> m_CleanOriginalVertices; 
    std::vector<Vector> m_CleanCurrentVertices;
    std::vector<unsigned int> m_CleanIndices;
    
    std::vector<int> m_VertexMapToClean;

    std::vector<Eigen::Matrix3f> m_CellRotations;

    std::vector<int> m_SelectedIndicesClean;

    std::vector<int> lockedIndices;//TODO for visualization for now
    std::vector<int> movableIndices;


    std::vector<int> m_FixedIndicesClean;    

    Eigen::SparseMatrix<float, Eigen::RowMajor> weights_Full;
    
    Eigen::SparseMatrix<float, Eigen::RowMajor> L;
    
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float>> solver;
    bool m_FactorizationOk = false;
    
    std::vector<int> globalToReduced; 
    std::vector<int> reducedToGlobal; 


    Eigen::MatrixXf m_V_Render;

    const float normalRadius = 0.5f;      
    const float normalEdgeWeight = 0.1f; 
};