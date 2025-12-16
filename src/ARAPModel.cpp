#include "ARAPModel.h"
#include <iostream>
#include <algorithm>

ARAPModel::ARAPModel(const char* ModelFile, bool FitSize, Vector initScale)
    : Model(ModelFile, FitSize, initScale), m_HandleIndex(-1), m_HandleOffset(0.1, 0.1, 0.1) // temp translation
{
    // for (int i = 0; i < 20; ++i)
    // {
    //     m_AnchorIndices.push_back(i);
    //     m_SelectedIndices.push_back(i);
    // }
    // m_HandleIndex = 2000;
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
    m_CellRotations.resize(vertices.size());

    std::vector<Eigen::Triplet<float>> lCoefficients = computeARAPWeights();

    weights_Full.resize(vertices.size(), vertices.size());
    weights_Full.setFromTriplets(lCoefficients.begin(), lCoefficients.end());

    weights_Full.makeCompressed();

    std::cout << "weights_Full nnz=" << weights_Full.nonZeros() << std::endl;
    std::cout << "avg nnz/row = " << (float)weights_Full.nonZeros() / vertices.size() << " (should be ~6 as this is the #constraints per vertex)" << std::endl;

    // updateGlobalMatrix();
    std::cout << "ARAP initialized with " << m_CurrentVertices.size() << " vertices." << std::endl;
}

void ARAPModel::selectVertex(int index)
{
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size())) return;
    if (!isSelected(index))
    {
        m_SelectedIndices.push_back(index);
        if (m_HandleIndex == -1)
        {
            // make the first selected vertex the handle
            m_HandleIndex = index;
        }
        else
        {
            m_AnchorIndices.push_back(index);
        }
    }
    else
    {
        deselectVertex(index);
    }
    if (m_HandleIndex != -1 and m_AnchorIndices.size() > 4) {
        updateGlobalMatrix();
    }
}

void ARAPModel::deselectVertex(int index)
{
    auto it = std::find(m_SelectedIndices.begin(), m_SelectedIndices.end(), index);
    if (it != m_SelectedIndices.end())
    {
        m_SelectedIndices.erase(it);
    }
    if (index == m_HandleIndex)
    {
        m_HandleIndex = -1;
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
    if (m_AnchorIndices.size() > 4 and m_HandleIndex != -1)
    {
        computeLocalStep();

        computeGlobalStep();

        updateMesh();
    }
}

void ARAPModel::updateGlobalMatrix()
{
    globalToReduced.clear();
    reducedToGlobal.clear();
    globalToReduced.resize(m_CurrentVertices.size());
    int numFreeVerts = 0;
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        if (isSelected(i))
        {
            globalToReduced[i] = -1;
        }
        else
        {
            globalToReduced[i] = numFreeVerts++;
            reducedToGlobal.push_back(i);
        }
    }

    std::vector<Eigen::Triplet<float>> reducedTriplets;
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        if (isSelected(i)) continue;
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            assert(it.row() == i);
            assert(!std::isnan(it.value()) and !std::isinf(it.value()));
            if (not isSelected(j))
            {
                reducedTriplets.emplace_back(globalToReduced[i], globalToReduced[j], it.value());
            }
        }
    }
    L.resize(numFreeVerts, numFreeVerts);
    L.setFromTriplets(reducedTriplets.begin(), reducedTriplets.end());
    L.makeCompressed();
    std::cout << "Reduced Laplacian-Beltrami stats:" << std::endl;
    std::cout << "L: " << L.rows() << "x" << L.cols()
      << " nnz=" << L.nonZeros() << "\n";
    std::cout << "selected=" << m_SelectedIndices.size()
              << " free=" << numFreeVerts << "\n";

    solver.compute(L);
    assert(solver.info() == Eigen::Success);
}

void ARAPModel::computeLocalStep()
{
#pragma omp parallel for
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        Eigen::Matrix3f covarianceMatrix = Eigen::Matrix3f::Zero();;
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            assert(it.row() == i);
            if (j == i) continue;

            float weight = -it.value();
            auto e_i_j = (m_OriginalVertices[i] - m_OriginalVertices[j]).toEigenVector();
            auto e_i_j_prime = (m_CurrentVertices[i] - m_CurrentVertices[j]).toEigenVector();
            covarianceMatrix += weight * e_i_j * e_i_j_prime.transpose();
        }
        // Exercise 5 rotation matrix from SVD code
        Eigen::JacobiSVD svd(covarianceMatrix, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const Eigen::Matrix3f& U = svd.matrixU();
        const Eigen::Matrix3f& V = svd.matrixV();

        const float d = (U * V.transpose()).determinant();
        Eigen::Matrix3f D = Eigen::Matrix3f::Identity();
        D(2, 2) = d;

        m_CellRotations[i] = U * D * V.transpose();
    }
}

void ARAPModel::computeGlobalStep()
{
    Eigen::VectorXf b_x = Eigen::VectorXf::Zero(m_CurrentVertices.size() - m_SelectedIndices.size());
    Eigen::VectorXf b_y = Eigen::VectorXf::Zero(m_CurrentVertices.size() - m_SelectedIndices.size());
    Eigen::VectorXf b_z = Eigen::VectorXf::Zero(m_CurrentVertices.size() - m_SelectedIndices.size());

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        if (isSelected(i)) continue; // constraints only appear on RHS

        int reducedIndex = globalToReduced[i];
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            assert(it.row() == i);
            float weight = -it.value();
            if (isSelected(j))
            {
                if (j == m_HandleIndex)
                {
                    // add translated constraint to RHS
                    sum += weight * (m_OriginalVertices[m_HandleIndex].toEigenVector() + m_HandleOffset);
                }
                else
                {
                    // lock anchor in place
                    sum += weight * m_OriginalVertices[j].toEigenVector();
                }
                continue;
            }
            auto e_i_j = (m_OriginalVertices[i] - m_OriginalVertices[j]).toEigenVector();
            auto R = m_CellRotations[i] + m_CellRotations[j];
            sum += (weight / 2.0f) * R * e_i_j;
        }
        b_x[reducedIndex] = sum[0];
        b_y[reducedIndex] = sum[1];
        b_z[reducedIndex] = sum[2];
    }
    // use Laplacian with the constrained vertices removed to solve for updated positions
    Eigen::VectorXf p_prime_x = solver.solve(b_x);
    Eigen::VectorXf p_prime_y = solver.solve(b_y);
    Eigen::VectorXf p_prime_z = solver.solve(b_z);

    assert(solver.info() == Eigen::Success);

    for (size_t i = 0; i < b_x.size(); ++i)
    {
        size_t globalIndex = reducedToGlobal[i];
        // save current position
        // m_OriginalVertices[globalIndex] = m_CurrentVertices[globalIndex];
        // update all free vertices
        m_CurrentVertices[globalIndex].X = p_prime_x[i];
        m_CurrentVertices[globalIndex].Y = p_prime_y[i];
        m_CurrentVertices[globalIndex].Z = p_prime_z[i];
    }

}

void ARAPModel::updateMesh()
{
    if (MeshCount == 0) return;

    VertexBuffer& vb = pMeshes[0].VB;

    // move handle seperately
    m_CurrentVertices[m_HandleIndex].X = m_OriginalVertices[m_HandleIndex].X + m_HandleOffset.x();
    m_CurrentVertices[m_HandleIndex].Y = m_OriginalVertices[m_HandleIndex].Y + m_HandleOffset.y();
    m_CurrentVertices[m_HandleIndex].Z = m_OriginalVertices[m_HandleIndex].Z + m_HandleOffset.z();

    std::vector<Vector> normals = vb.normals();
    std::vector<Color> colors = vb.colors();
    std::vector<Vector> tex0 = vb.texcoord0();

    vb.begin();

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        if (i < normals.size()) vb.addNormal(normals[i]);

        if (isSelected(static_cast<int>(i)))
        {
            vb.addColor(Color(1.0f, 0.0f, 0.0f));
        }
        else
        {
            vb.addColor(Color(1.0f, 1.0f, 1.0f));
        }

        if (i < tex0.size()) vb.addTexcoord0(tex0[i].X, tex0[i].Y, tex0[i].Z);

        vb.addVertex(m_CurrentVertices[i]);
    }

    vb.end();
}

float ARAPModel::computeCotan(const Vector& u, const Vector& v) const
{
    float dot = u.dot(v);
    float length = (u.cross(v)).length();

    float result = dot / length;
    result = std::clamp(result, -1e6f, 1e6f);

    assert(not std::isnan(result) and not std::isinf(result));
    return result;
}

std::vector<Eigen::Triplet<float>> ARAPModel::computeARAPWeights() const
{
    const auto& vertices = m_CurrentVertices;
    const auto& indices = pMeshes[0].IB.getIndices();
    std::vector<Eigen::Triplet<float>> coefficients;

    std::cout << "IB indices size = " << indices.size() << "\n";
    std::cout << "Assuming triangles = " << indices.size() / 3 << "\n";

    size_t deg = 0;
    for (size_t k = 0; k + 2 < indices.size(); k += 3) {
        unsigned i1 = indices[k], i2 = indices[k+1], i3 = indices[k+2];
        if (i1 == i2 || i2 == i3 || i3 == i1) { deg++; continue; }

        const Vector& v1 = vertices[i1];
        const Vector& v2 = vertices[i2];
        const Vector& v3 = vertices[i3];

        float area2 = (v2 - v1).cross(v3 - v1).length();
        if (area2 < 1e-10f) deg++;
    }
    std::cout << "Degenerate triangles (repeat or near-zero area): " << deg << "\n";


    for (size_t i = 0; i < indices.size(); i += 3)
    {
        // get all 3 vertices of the triangle
        const unsigned int i1 = indices[i];
        const unsigned int i2 = indices[i + 1];
        const unsigned int i3 = indices[i + 2];
        const Vector& v1 = vertices[i1];
        const Vector& v2 = vertices[i2];
        const Vector& v3 = vertices[i3];

        // cotan needs the outgoing vectors for each vertex
        // ie. angle v1 computed with v12 and v13
        float cot1 = computeCotan(v2 - v1, v3 - v1);
        float cot2 = computeCotan(v3 - v2, v1 - v2);
        float cot3 = computeCotan(v1 - v3, v2 - v3);

        // cotan of v -> part of weight of edge "opposing" v ->
        // cot(v1) accumulates into w23 (part of weigth of edge between the other two verts in the tri)
        // L must be symmetric (= edge graph undirected) -> always add (i, j, w) and (j, i, w)
        // diag(L)[i] = sum of weights of all edges of i -> w must be added to the diagonal
        // Accumulation is handled by Eigen

        // Edge (i1, i2)
        coefficients.emplace_back(i1, i2, cot3 * -0.5);
        coefficients.emplace_back(i2, i1, cot3 * -0.5);
        // diagonal
        coefficients.emplace_back(i1, i1, cot3 * 0.5);
        coefficients.emplace_back(i2, i2, cot3 * 0.5);

        // Edge (i2, i3)
        coefficients.emplace_back(i2, i3, cot1 * -0.5);
        coefficients.emplace_back(i3, i2, cot1 * -0.5);
        // diagonal
        coefficients.emplace_back(i2, i2, cot1 * 0.5);
        coefficients.emplace_back(i3, i3, cot1 * 0.5);

        // Edge (i3, i1)
        coefficients.emplace_back(i3, i1, cot2 * -0.5);
        coefficients.emplace_back(i1, i3, cot2 * -0.5);
        // diagonal
        coefficients.emplace_back(i3, i3, cot2 * 0.5);
        coefficients.emplace_back(i1, i1, cot2 * 0.5);
    }
    return coefficients;
}

bool ARAPModel::pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos)
{
    if (MeshCount == 0) return false;

    float bestDist = maxDistance;
    int bestIdx = -1;
    Vector bestPos;

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i)
    {
        Vector diff = m_CurrentVertices[i] - ray.origin;
        float t = diff.dot(ray.direction);
        Vector closest = ray.origin + ray.direction * t;
        float dist = (m_CurrentVertices[i] - closest).length();

        if (dist < bestDist)
        {
            bestDist = dist;
            bestIdx = static_cast<int>(i);
            bestPos = m_CurrentVertices[i];
        }
    }

    if (bestIdx != -1)
    {
        outVertexIndex = bestIdx;
        outWorldPos = bestPos;
        std::cout << "Picked closest vertex " << bestIdx << " at ("
            << bestPos.X << ", " << bestPos.Y << ", " << bestPos.Z
            << ") distance: " << bestDist << std::endl;
        selectVertex(bestIdx);
        return true;
    }

    return false;
}
