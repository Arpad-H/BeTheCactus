#include "Model.h"
#include <vector>
#include "Ray.h"
#include <Eigen/Dense>
#include <Eigen/SparseCholesky>

bool intersectRayPlane(const Ray& ray, const Vector& planePoint, const Vector& planeNormal, Vector& outIntersection);

class EigenARAPModel : public Model {
public:
    EigenARAPModel(const char* ModelFile, bool FitSize, Vector initScale);
    virtual ~EigenARAPModel();

    virtual void update(float dt) override;

    void selectVertex(int index);
    void deselectVertex(int index);
    void clearSelection();
    bool isSelected(int index) const;
    bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos);
    bool dragVertex(const Ray& ray, const Ray& ray2, float maxDistance);
    const std::vector<int>& getSelectedIndices() const;

    void moveVertexTo(int index, const Vector& newPos);
    const Vector& getVertex(int index) const { return m_CurrentVertices[index]; }
    void updateMesh();
    void resetVertices();
    void finishDragging();

    bool isFixed(int index) const;
    const std::vector<int>& getFixedIndices() const { return m_AnchorIndices; }
    void deformWithARAP(int handleIndex, const Vector& handleTarget);

private:
    void initializeARAP();
    void updateGlobalMatrix();
    void computeLocalStep();
    void computeGlobalStep();

    float computeCotan(const Vector& u, const Vector& v) const;
    std::vector<Eigen::Triplet<float>> computeARAPWeights() const;
    bool isDragging;

    int m_maxIterations = 1;

    std::vector<Vector> m_CurrentVertices;
    std::vector<Vector> m_OriginalVertices;
    std::vector<int> m_SelectedIndices;
    int m_HandleIndex;
    std::vector<int> m_AnchorIndices;

    Eigen::Vector3f m_HandleOffset;

    // Laplace-Beltrami operator
    Eigen::SparseMatrix<float, Eigen::RowMajor> weights_Full;
    // operator with the constrained vertices removed
    Eigen::SparseMatrix<float, Eigen::RowMajor> L;
    // Cholesky solver for L
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float, Eigen::RowMajor>> solver;

    std::vector<Eigen::Matrix3f> m_CellRotations;

    // for mapping the global indices to the reduced indices
    std::vector<int> globalToReduced;
    // and back
    std::vector<int> reducedToGlobal;
};
