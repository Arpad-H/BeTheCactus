#ifndef ARAP_VISUALIZER_ARAPMODEL_H
#define ARAP_VISUALIZER_ARAPMODEL_H

#include "Model.h"
#include <vector>
#include "Ray.h"


class ARAPModel : public Model {
public:
    ARAPModel(const char* ModelFile, bool FitSize, Vector initScale);
    virtual ~ARAPModel();

    virtual void update(float dt) override;

    void selectVertex(int index);
    void deselectVertex(int index);
    void clearSelection();
    bool isSelected(int index) const;
    bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos) const;
    const std::vector<int>& getSelectedIndices() const;
    void moveVertexTo(int index, const Vector& newPos);
    const Vector& getVertex(int index) const { return m_CurrentVertices[index]; }
    void updateMesh();
    void resetVertices();

    bool isFixed(int index) const;
    const std::vector<int>& getFixedIndices() const { return m_FixedIndices; }

private:
    void initializeARAP();
    void computeEnergy();
    void computeLocalStep();
    void computeGlobalStep();

    std::vector<Vector> m_CurrentVertices;
    std::vector<Vector> m_OriginalVertices;
    std::vector<int> m_SelectedIndices;
    std::vector<int> m_FixedIndices;
};

#endif
