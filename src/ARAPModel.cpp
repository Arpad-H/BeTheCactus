#include "ARAPModel.h"
#include "IndexBuffer.h"
#include <igl/remove_duplicate_vertices.h>

#include <iostream>
#include <algorithm>
#include <numeric>
#include <cmath>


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
    
    const int n = static_cast<int>(vertices.size());
    Eigen::MatrixXd V_raw(n, 3);
    for (int i = 0; i < n; ++i) {
        V_raw(i, 0) = vertices[i].X;
        V_raw(i, 1) = vertices[i].Y;
        V_raw(i, 2) = vertices[i].Z;
    }

    IndexBuffer& ib = pMeshes[0].IB;
    const std::vector<unsigned int>& idx = ib.getIndices();
    const int numFaces = static_cast<int>(idx.size() / 3);
    Eigen::MatrixXi F_raw(numFaces, 3);
    for (int f = 0; f < numFaces; ++f) {
        F_raw(f, 0) = static_cast<int>(idx[3 * f + 0]);
        F_raw(f, 1) = static_cast<int>(idx[3 * f + 1]);
        F_raw(f, 2) = static_cast<int>(idx[3 * f + 2]);
    }

    std::cout << "Raw mesh: " << V_raw.rows() << " vertices, " << F_raw.rows() << " faces" << std::endl;

    // Merge duplicate vertices
    Eigen::MatrixXd V_clean;
    Eigen::VectorXi SVI, SVJ;
    igl::remove_duplicate_vertices(V_raw, 0, V_clean, SVI, SVJ);

    std::cout << "After merging: " << V_clean.rows() << " unique vertices" << std::endl;
    std::cout << "SVI size: " << SVI.size() << " (new->old), SVJ size: " << SVJ.size() << " (old->new)" << std::endl;

    // SVJ maps old vertex index -> new vertex index
    Eigen::MatrixXi F_clean(F_raw.rows(), 3);
    for (int f = 0; f < F_raw.rows(); ++f) {
        F_clean(f, 0) = SVJ(F_raw(f, 0)); 
        F_clean(f, 1) = SVJ(F_raw(f, 1));
        F_clean(f, 2) = SVJ(F_raw(f, 2));
    }

    std::cout << "Cleaned mesh: " << V_clean.rows() << " vertices, " << F_clean.rows() << " faces" << std::endl;

    m_V = V_clean;
    m_F = F_clean;
    m_U = m_V;

    m_vertexMapToARAP.resize(n);
    for (int i = 0; i < n; ++i) {
        m_vertexMapToARAP[i] = SVJ(i); 
    }

    m_OriginalVertices = vertices;
    m_CurrentVertices = vertices;

    m_FixedIndices.clear();
    const int nARAP = static_cast<int>(m_V.rows());
    std::vector<int> order(nARAP);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(),
              [&](int a, int b) {
                  return m_V(a, 1) < m_V(b, 1); 
              });

    const size_t numFixed = std::min<size_t>(10, order.size());
    m_FixedIndices.assign(order.begin(), order.begin() + numFixed);

    m_arapData = std::make_unique<igl::ARAPData>();
    m_arapPrecomputed = false;

    std::cout << "ARAP initialized with " << nARAP << " unique vertices. Fixed " << m_FixedIndices.size() << " base vertices." << std::endl;
}

static bool intersectRayWithPlane(const Ray& ray, const Vector& planePoint, const Vector& planeNormal, Vector& outIntersection)
{
    float denom = planeNormal.dot(ray.direction);
    if (std::abs(denom) < 1e-6f) return false;

    float t = (planePoint - ray.origin).dot(planeNormal) / denom;
    if (t < 0) return false;

    outIntersection = ray.origin + ray.direction * t;
    return true;
}

bool ARAPModel::dragVertex(const Ray& r1, const Ray& r2, float maxDistance)
{
    static int draggedVertex = -1;
    static Vector handleOriginalPos;

    if (!m_isDragging)
    {
        float bestDist = maxDistance;
        int bestIdx = -1;
        Vector bestPos;

        for (size_t i = 0; i < m_OriginalVertices.size(); ++i)
        {
            const Vector& v = m_CurrentVertices[i];
            Vector diff = v - r1.origin;
            float t = diff.dot(r1.direction);
            if (t < 0) continue;
            Vector closest = r1.origin + r1.direction * t;
            float dist = (v - closest).length();
            if (dist < bestDist)
            {
                bestDist = dist;
                bestIdx = (int)i;
                bestPos = v;
            }
        }

        if (bestIdx < 0) return false;

        VertexBuffer& vb = pMeshes[0].VB;
        vb.clearHighlights();
        vb.highlightVertex(bestIdx, 1.0f);

        draggedVertex = bestIdx;
        handleOriginalPos = m_CurrentVertices[draggedVertex];
        m_isDragging = true;

        selectVertex(draggedVertex);
    }

    Vector camDir = r2.direction;
    Vector targetPos;
    if (!intersectRayWithPlane(r2, handleOriginalPos, camDir, targetPos))
        return false;

    deformWithARAP(draggedVertex, targetPos);

    return true;
}

void ARAPModel::finishDragging()
{
    m_isDragging = false;

    VertexBuffer& vb = pMeshes[0].VB;
    vb.clearHighlights();
    clearSelection();
}

const std::vector<int>& ARAPModel::getMovableIndices() const
{
    return m_MovableIndices;
}

const std::vector<int>& ARAPModel::getLockedIndices() const
{
    return m_LockedIndices;
}

void ARAPModel::setVertexMovable(int index)
{
    if (index < 0 || index >= (int)m_CurrentVertices.size()) return;
    
    // Avoid duplicates
    if (std::find(m_MovableIndices.begin(), m_MovableIndices.end(), index) == m_MovableIndices.end()) {
        m_MovableIndices.push_back(index);
    }
}

void ARAPModel::setVertexLocked(int index)
{
    if (index < 0 || index >= (int)m_CurrentVertices.size()) return;
    
    // Avoid duplicates
    if (std::find(m_LockedIndices.begin(), m_LockedIndices.end(), index) == m_LockedIndices.end()) {
        m_LockedIndices.push_back(index);
    }
}

Eigen::MatrixXf& ARAPModel::getVertexPositions()
{
    if (m_V_Render.rows() != (int)m_CurrentVertices.size() || m_V_Render.cols() != 3) {
        m_V_Render.resize(m_CurrentVertices.size(), 3);
    }

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        m_V_Render(i, 0) = m_CurrentVertices[i].X;
        m_V_Render(i, 1) = m_CurrentVertices[i].Y;
        m_V_Render(i, 2) = m_CurrentVertices[i].Z;
    }
    return m_V_Render;
}

void ARAPModel::selectVertex(int index)
{
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size())) return;
    if (isFixed(index)) return;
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

Vector ARAPModel::getVertex(int index) const
{
    if (index >= 0 && index < static_cast<int>(m_CurrentVertices.size()))
    {
        return m_CurrentVertices[index];
    }
    return Vector(0, 0, 0);
}

int ARAPModel::getVertexCount() const
{
    return static_cast<int>(m_CurrentVertices.size());
}

bool ARAPModel::isFixed(int arapIndex) const
{
    return std::find(m_FixedIndices.begin(), m_FixedIndices.end(), arapIndex) != m_FixedIndices.end();
}

void ARAPModel::moveVertexTo(int index, const Vector& newPos)
{
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size()))
        return;

    if (isFixed(index))
        return;

    m_CurrentVertices[index] = newPos;
    updateMesh();
}

void ARAPModel::resetVertices()
{
    if (m_OriginalVertices.empty())
        return;

    m_CurrentVertices = m_OriginalVertices;
    m_U = m_V;

    m_arapPrecomputed = false;

    clearSelection();
    updateMesh();

    std::cout << "ARAP vertices reset to original positions." << std::endl;
}


void ARAPModel::deformWithARAP(int originalIndex, const Vector& handleTarget)
{
    if (originalIndex < 0 || originalIndex >= static_cast<int>(m_vertexMapToARAP.size()))
        return;

    int handleIndex = m_vertexMapToARAP[originalIndex];

    if (handleIndex < 0 || handleIndex >= static_cast<int>(m_V.rows()))
        return;

    std::vector<int> constraints = m_FixedIndices;

    if (!isFixed(handleIndex)) {
        constraints.push_back(handleIndex);
    }

    const int nb = static_cast<int>(constraints.size());
    if (nb == 0) return;

    m_b.resize(nb);
    m_bc.resize(nb, 3);

    for (int i = 0; i < nb; ++i) {
        const int vi = constraints[i];
        m_b(i) = vi;

        if (vi == handleIndex && !isFixed(vi)) {
            m_bc(i, 0) = handleTarget.X;
            m_bc(i, 1) = handleTarget.Y;
            m_bc(i, 2) = handleTarget.Z;
        } else {
            m_bc(i, 0) = m_U(vi, 0);
            m_bc(i, 1) = m_U(vi, 1);
            m_bc(i, 2) = m_U(vi, 2);
        }
    }

    m_arapData = std::make_unique<igl::ARAPData>();
    m_arapData->energy = igl::ARAP_ENERGY_TYPE_SPOKES;
    m_arapData->max_iter = 20;

    const int dim = 3;
    if (!igl::arap_precomputation(m_V, m_F, dim, m_b, *m_arapData)) {
        std::cerr << "ARAP precomputation failed!" << std::endl;
        return;
    }

    igl::arap_solve(m_bc, *m_arapData, m_U);

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        int arapIdx = m_vertexMapToARAP[i];
        m_CurrentVertices[i].X = static_cast<float>(m_U(arapIdx, 0));
        m_CurrentVertices[i].Y = static_cast<float>(m_U(arapIdx, 1));
        m_CurrentVertices[i].Z = static_cast<float>(m_U(arapIdx, 2));
    }

    updateMesh();
}
