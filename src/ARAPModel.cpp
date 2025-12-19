#include "ARAPModel.h"
#include <iostream>
#include <algorithm>

ARAPModel::ARAPModel(const char* ModelFile, bool FitSize, Vector initScale)
    : Model(ModelFile, FitSize, initScale)
{
    initializeARAP();
}

ARAPModel::~ARAPModel()
{
}

void ARAPModel::initializeARAP()
{
    if (MeshCount == 0) return;

    const auto& vertices = pMeshes[0].VB.vertices();
    m_OriginalVertices = vertices;
    m_CurrentVertices = vertices;

    std::cout << "ARAP initialized with " << m_CurrentVertices.size() << " vertices." << std::endl;
}

void ARAPModel::selectVertex(int index)
{
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size())) return;
    if (!isSelected(index)) {
        m_SelectedIndices.push_back(index);
    }
}

void ARAPModel::deselectVertex(int index)
{
    auto it = std::find(m_SelectedIndices.begin(), m_SelectedIndices.end(), index);
    if (it != m_SelectedIndices.end()) {
        m_SelectedIndices.erase(it);
    }
}

void ARAPModel::clearSelection()
{
    m_SelectedIndices.clear();
}

bool ARAPModel::isSelected(int index) const
{
    return std::find(m_SelectedIndices.begin(), m_SelectedIndices.end(), index) != m_SelectedIndices.end();
}

const std::vector<int>& ARAPModel::getSelectedIndices() const
{
    return m_SelectedIndices;
}

void ARAPModel::update(float dt)
{
    computeEnergy();

    computeLocalStep();

    computeGlobalStep();

    updateMesh();
}

void ARAPModel::computeEnergy()
{
}

void ARAPModel::computeLocalStep()
{
}

void ARAPModel::computeGlobalStep()
{
}

void ARAPModel::updateMesh()
{
    if (MeshCount == 0) return;

    VertexBuffer& vb = pMeshes[0].VB;
    
    std::vector<Vector> normals = vb.normals();
    std::vector<Color> colors = vb.colors();
    std::vector<Vector> tex0 = vb.texcoord0();
    
    vb.begin();

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        if (i < normals.size()) vb.addNormal(normals[i]);
        
        if (isSelected(static_cast<int>(i))) {
            vb.addColor(Color(1.0f, 0.0f, 0.0f));
        } else if (i < colors.size()) {
            vb.addColor(colors[i]);
        }
        
        if (i < tex0.size()) vb.addTexcoord0(tex0[i].X, tex0[i].Y, tex0[i].Z);
        
        vb.addVertex(m_CurrentVertices[i]);
    }

    vb.end();
}

bool ARAPModel::pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos) const {
    if (MeshCount == 0) return false;

    float bestDist = maxDistance;
    int bestIdx = -1;
    Vector bestPos;

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        Vector diff = m_CurrentVertices[i] - ray.origin;
        float t = diff.dot(ray.direction);
        Vector closest = ray.origin + ray.direction * t;
        float dist = (m_CurrentVertices[i] - closest).length();

        if (dist < bestDist) {
            bestDist = dist;
            bestIdx = static_cast<int>(i);
            bestPos = m_CurrentVertices[i];
        }
    }

    if (bestIdx != -1) {
        outVertexIndex = bestIdx;
        outWorldPos = bestPos;
        std::cout << "Picked closest vertex " << bestIdx << " at ("
                  << bestPos.X << ", " << bestPos.Y << ", " << bestPos.Z
                  << ") distance: " << bestDist << std::endl;
        return true;
    }

    return false;
}

void ARAPModel::moveVertexTo(int index, const Vector& newPos)
{
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size()))
        return;

    m_CurrentVertices[index] = newPos;

    updateMesh();
}

void ARAPModel::resetVertices()
{
    if (m_OriginalVertices.empty())
        return;

    m_CurrentVertices = m_OriginalVertices;

    clearSelection();
    updateMesh();

    std::cout << "ARAP vertices reset to original positions." << std::endl;
}
