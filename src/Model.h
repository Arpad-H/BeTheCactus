// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.

#ifndef ARAP_VISUALIZER_MODEL_H
#define ARAP_VISUALIZER_MODEL_H


#include <stdio.h>
#include "BaseModel.h"
#include <assimp/cimport.h>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include "VertexBuffer.h"
#include "IndexBuffer.h"
#include "Texture.h"
#include "AABB.h"
#include <string>

class Model : public BaseModel
{
public:
    Model();
    Model(const char* ModelFile, bool FitSize, Vector initScale);
    virtual ~Model();

    struct Triangle { int x, y, z; };

    bool load(const char* ModelFile, bool FitSize, Vector initScale);
    virtual void draw(const BaseCamera& Cam,GLenum mode = GL_TRIANGLES);
    const AABB& boundingBox() const { return BoundingBox; }
    bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos);
    virtual int getVertexCount() const { return 0; }
    virtual Vector getVertex(int index) const {return Vector(0,0,0);};
    virtual int getTriangleCount() const { return 0; }
    
    virtual Triangle getTriangle(int index) const { return {0, 0, 0}; }
    virtual void clearSelection() {};
    virtual void updateMesh() {};
    virtual void finishDragging() {};
    virtual bool dragVertex(const Ray& ray, const Ray& ray2, float maxDistance) {return false;};
    const virtual std::vector<int> &getMovableIndices() const {
        static const std::vector<int> empty; 
        return empty;
    };
    const virtual std::vector<int> &getLockedIndices() const {
        static const std::vector<int> empty; 
        return empty;
    };
    virtual void resetVertices() {};
    virtual Eigen::MatrixXf& getVertexPositions() {
        static Eigen::MatrixXf empty;
        return empty;
    };
    virtual void setVertexLocked(int index) {};
    virtual void deselectVertex(int index) {};
    virtual void setVertexMovable(int index) {};
    virtual void selectVertex(int index) {}
    virtual void deformWithARAP(int handleIndex, const Vector& handleTarget) {}
    //const Texture* getDiffuseTex();
protected: // protected types
    struct Mesh
    {
        Mesh()  {}
        VertexBuffer VB;
        IndexBuffer IB;
        int MaterialIdx;
    };
    struct Material
    {
        Material() : DiffTex(NULL), DiffColor(1,1,1),SpecColor(0.3f,0.3f,0.3f), AmbColor(0,0,0), SpecExp(10) {}
        Color DiffColor;
        Color SpecColor;
        Color AmbColor;
        float SpecExp;
        const Texture* DiffTex;
    };
    struct Node
    {
        Node() : Parent(NULL), Children(NULL), ChildCount(0), MeshCount(0), Meshes(NULL) {}
        Engine::Matrix Trans;
        Engine::Matrix GlobalTrans;
        int* Meshes;
        unsigned int MeshCount;
        Node* Parent;
        Node* Children;
        unsigned int ChildCount;
        std::string Name;
    };

protected: // protected methods
    void loadMeshes(const aiScene* pScene, bool FitSize, Vector initScale);
    void loadMaterials(const aiScene* pScene);
    void calcBoundingBox( const aiScene* pScene, AABB& Box);

    void loadNodes(const aiScene* pScene);
    void copyNodesRecursive(const aiNode* paiNode, Node* pNode);
    Engine::Matrix convert(const aiMatrix4x4& m);
    void applyMaterial( unsigned int index);
    void deleteNodes(Node* pNode);

protected: // protected member variables
    Mesh* pMeshes;
    unsigned int MeshCount;
    Material* pMaterials;
    unsigned int MaterialCount;
    AABB BoundingBox;

    std::string Filepath; // stores pathname and filename
    std::string Path; // stores path without filename
    Node RootNode;

};

#endif //ARAP_VISUALIZER_MODEL_H