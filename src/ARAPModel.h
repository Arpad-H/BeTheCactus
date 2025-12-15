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

private:
    void initializeARAP();
    void computeEnergy();
    void computeLocalStep();
    void computeGlobalStep();
    void updateMesh();

    std::vector<Vector> m_CurrentVertices;
    std::vector<Vector> m_OriginalVertices;
    std::vector<int> m_SelectedIndices;
};

#endif
