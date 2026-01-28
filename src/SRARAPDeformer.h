#ifndef SRARAPDEFORMER_H
#define SRARAPDEFORMER_H

#include "Model.h"
#include "VertexBuffer.h"
#include "IndexBuffer.h"
#include "Ray.h"
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <vector>
#include <array>

class SRARAPDeformer : public Model {
public:
    SRARAPDeformer();
    SRARAPDeformer(const char* path, bool FitSize = false, Vector initScale = Vector(1, 1, 1));
    virtual ~SRARAPDeformer();

    void initializeARAP();
    void clearSelection();
    void deformWithARAP(int handleIndex, const Vector& handleTarget);
    void selectVertex(int index);
    void resetVertices();

    Vector getVertex(int index) const;
    int getVertexCount() const;

    void setAlpha(float alpha) { m_Alpha = alpha; }
    void setMaxIterations(int iterations) { m_MaxIterations = iterations; }
    void setLocalRelaxations(int relaxations) { m_LocalRelaxations = relaxations; }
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
    
    void updateMesh();

    bool dragVertex(const Ray& ray, const Ray& ray2, float maxDistance);
    void finishDragging();
    const std::vector<int> &getMovableIndices() const;
    const std::vector<int> &getLockedIndices() const;
    void setVertexMovable(int index);
    Eigen::MatrixXf& getVertexPositions();
    void setVertexLocked(int index);

private:
    struct TriangleData {
        std::array<int, 3> vertexIndices;
        std::array<float, 3> cotanWeights;
        std::vector<int> neighborTriangles;
        float area;
    };

    void mergeDuplicateVertices();
    void buildTriangleData();
    void buildTriangleAdjacency();
    void buildVertexToTriangleMap();
    void buildVertexLaplacian();
    
    void updateGlobalMatrix();
    void computeLocalStep();
    void computeGlobalStep();

    float computeCotan(const Vector& u, const Vector& v) const;
    bool intersectRayWPlane(const Ray& ray, const Vector& planePos, const Vector& planeNormal, Vector& outIntersection);

    std::vector<Vector> m_OriginalVertices;
    std::vector<Vector> m_CurrentVertices;

    std::vector<Vector> m_CleanVertices;
    std::vector<Vector> m_CleanOriginalVertices;
    std::vector<Vector> m_CleanCurrentVertices;
    std::vector<unsigned int> m_CleanIndices;
    std::vector<int> m_VertexMapToClean;

    std::vector<TriangleData> m_Triangles;
    std::vector<Eigen::Matrix3f> m_TriangleRotations;
    std::vector<std::vector<int>> m_VertexToTriangles;

    float m_TotalArea;
    float m_Alpha;
    int m_MaxIterations;
    int m_LocalRelaxations;
    std::vector<int> m_HandleIndicesClean; 

    std::vector<int> m_FixedIndicesClean;
    std::vector<int> movableIndices; 
    std::vector<int> lockedIndices; 
    int m_HandleIndex;
    bool isDragging = false; 

    Eigen::SparseMatrix<float, Eigen::RowMajor> m_WeightMatrix;
    Eigen::SparseMatrix<float, Eigen::RowMajor> m_ReducedMatrix;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float>> m_Solver;
    Eigen::MatrixXf m_V_Render;  

    std::vector<int> m_GlobalToReduced;
    std::vector<int> m_ReducedToGlobal;
};

#endif