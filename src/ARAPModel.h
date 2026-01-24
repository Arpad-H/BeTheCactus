#ifndef ARAP_VISUALIZER_ARAPMODEL_H
#define ARAP_VISUALIZER_ARAPMODEL_H

#include "Model.h"
#include <vector>
#include "Ray.h"
#include <Eigen/Core>
#include <igl/arap.h>
#include <memory>


class ARAPModel : public Model {
public:
    ARAPModel(const char* ModelFile, bool FitSize, Vector initScale);
    virtual ~ARAPModel();

    virtual void update(float dt) override;

    void selectVertex(int index) override;
    void deselectVertex(int index);
    void clearSelection() override;
    bool isSelected(int index) const;
    bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos) const;
    const std::vector<int>& getSelectedIndices() const;
    void moveVertexTo(int index, const Vector& newPos);
    Vector getVertex(int index) const override;
    void updateMesh() override;
    void resetVertices() override;
    int getVertexCount() const override;
    bool isFixed(int index) const;
    const std::vector<int>& getFixedIndices() const { return m_FixedIndices; }
    void deformWithARAP(int handleIndex, const Vector& handleTarget) override;
    
    // Add these new overrides
    void deformWithARAP(const std::vector<int>& handleIndices, const Vector& delta);
    bool dragVertex(const Ray& ray, const Ray& ray2, float maxDistance) override;
    void finishDragging() override;
    const std::vector<int>& getMovableIndices() const override;
    const std::vector<int>& getLockedIndices() const override;
    void setVertexMovable(int index) override;
    void setVertexLocked(int index) override;
    Eigen::MatrixXf& getVertexPositions() override;
    
    int getTriangleCount() const override { return (int)m_F.rows(); }
    
    Triangle getTriangle(int index) const override {
        return { m_F(index, 0), m_F(index, 1), m_F(index, 2) };
    }

    std::vector<int> m_vertexMapToARAP;   
    std::vector<int> m_vertexMapFromARAP; 

    const Eigen::MatrixXd& getV() const { return m_V; }
    const Eigen::MatrixXi& getF() const { return m_F; }

private:
    void initializeARAP();
    void computeEnergy();
    void computeLocalStep();
    void computeGlobalStep();

    std::vector<Vector> m_CurrentVertices;
    std::vector<Vector> m_OriginalVertices;
    std::vector<int> m_SelectedIndices;
    std::vector<int> m_FixedIndices;
    std::vector<int> m_MovableIndices;
    std::vector<int> m_LockedIndices;
    
    std::unique_ptr<igl::ARAPData> m_arapData; 
    bool m_arapPrecomputed = false;
    bool m_isDragging = false;
    
    Eigen::MatrixXd m_V;   // original positions (n x 3)
    Eigen::MatrixXd m_U;   // deformed positions (n x 3)
    Eigen::MatrixXi m_F;   // faces (m x 3)
    Eigen::VectorXi m_b;   // constrained vertex indices
    Eigen::MatrixXd m_bc;  // target positions for constraints (|b| x 3)
    Eigen::MatrixXf m_V_Render;  // for getVertexPositions()
};

#endif
